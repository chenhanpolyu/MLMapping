#include "map_awareness.h"

#include <algorithm>
#include <limits>


awareness_map_cylindrical::awareness_map_cylindrical()
{
}

// size_t awareness_map_cylindrical::mapIdx_out(Vec3I Rho_Phi_z)  //for using this function outside this class (not inline)
// {
//     return this->mapIdx(Rho_Phi_z(0), Rho_Phi_z(1), Rho_Phi_z(2));
// }


void awareness_map_cylindrical::setTbs(SE3 T_bs_in)
{
    this->T_bs = T_bs_in;
}

void awareness_map_cylindrical::init_map(double d_Rho, double d_Phi_deg, double d_Z, int n_Rho,
    int n_z_below, int n_z_over, bool apply_raycasting, double noise_coe,
    bool apply_odds_fusion, bool deduplicate_ray_misses)
{
    this->noise_coe_ = noise_coe;
    this->map_dRho = d_Rho;
    this->map_dPhi = d_Phi_deg * M_PI / 180;
    this->map_dZ = d_Z;

    this->map_nRho = n_Rho;
    this->map_nPhi = static_cast<int>(360 / d_Phi_deg);
    this->map_nZ = n_z_below + n_z_over + 1;
    cout << "localmap discretization to n_Rho: " << this->map_nRho << "  n_Phi:" << this->map_nPhi << "  n_Z:" << this->map_nZ << endl;
    this->map_center_z_idx = n_z_below;
    this->z_border_min = -(n_z_below * d_Z) - 0.5 * d_Z;
    this->nRho_x_nPhi = map_nRho * map_nPhi;
    this->map = std::unique_ptr<vector<CYLINDRICAL_CELL>>(new vector<CYLINDRICAL_CELL>());
    // this->map_tmp = std::unique_ptr<vector<CYLINDRICAL_CELL>>(new vector<CYLINDRICAL_CELL>());
    int idx_in_order = 0;
    diff_range = 10;
    for (int diff = -diff_range; diff < diff_range + 1; diff++)
    {
        vector<float> line;
        for (int r = 0; r < n_Rho; r++)
        {
            line.emplace_back(get_odds(diff, r));
            //   cout<<"odd: "<<line.back() << " at r: "<<r<<" at diff: "<<diff<<endl;
        }
        get_odds_table.emplace_back(line);
    }
    for (int z = 0; z < this->map_nZ; z++)
    {
        for (int phi = 0; phi < this->map_nPhi; phi++)
        {
            for (int rho = 0; rho < this->map_nRho; rho++)
            {
                struct CYLINDRICAL_CELL cell;
                cell.idx_rho = rho;
                cell.idx_phi = phi;
                cell.idx_z = z;
                double center_z = this->z_border_min + (this->map_dZ / 2) + (z * this->map_dZ);
                double center_rho = this->map_dRho / 2 + (rho * this->map_dRho);
                double center_phi = this->map_dPhi / 2 + (phi * this->map_dPhi);
                double center_x = center_rho * cos(center_phi);
                double center_y = center_rho * sin(center_phi);
                cell.center_pt = Vec3(center_x, center_y, center_z);
                cell.is_occupied = false;
                if (rho > 0)
                {
                    cell.raycasting_z_over_rho = (z - map_center_z_idx) / (rho * 1.0);
                }
                else
                {
                    cell.raycasting_z_over_rho = 0;
                }
                cell.idx = idx_in_order;
                idx_in_order++;
                this->map->emplace_back(cell);
                // this->map_tmp->emplace_back(cell);
            }
        }
    }
    cout << "awareness map contain " << map->size() << " cells" << endl;
    this->miss_idx_set.reserve(map->size());
    counted_ray_misses.assign(deduplicate_ray_misses ? map->size() : 0, false);
    this->in_range_flag_list.reserve(20000); // for MID360(20w points per second) at 10 HZ
    first_input = true;
    visibility_check = apply_raycasting;
    apply_odds_fusion_ = apply_odds_fusion;
}

bool awareness_map_cylindrical::xyz2RhoPhiZwithBoderCheck(Vec3 xyz_l, Vec3I &rhophiz, bool &can_do_cast)
{
    double rho = sqrt(pow(xyz_l(0), 2) + pow(xyz_l(1), 2));
    const double radial_cell = rho / map_dRho;
    const double vertical_cell = std::floor((xyz_l(2) - z_border_min) / map_dZ);
    if (!xyz_l.allFinite() || radial_cell > std::numeric_limits<int>::max() ||
        vertical_cell < std::numeric_limits<int>::min() ||
        vertical_cell > std::numeric_limits<int>::max())
    {
        can_do_cast = false;
        return false;
    }
    int rho_idx = static_cast<int>(radial_cell);
    // double phi0 = atan2(xyz_l(1),xyz_l(0));
    double phi = rho == 0.0 ? 0.0 : fast_atan2(xyz_l(1), xyz_l(0));
    // if (abs(phi - phi0) > 3)
    // cout<<"phi diff:"<<" "<<phi<<" "<<phi0<<" "<< xyz_l(1)/xyz_l(0)<<endl;
    // cout<<"phi diff: "<<abs(phi - phi0) << endl;
    if (phi < 0)
        phi += 2 * M_PI;
    int phi_idx = static_cast<int>(phi / this->map_dPhi);
    int z_idx = static_cast<int>(vertical_cell);
    rhophiz = Vec3I(rho_idx, phi_idx, z_idx);
    can_do_cast = (rho_idx >= 0 && phi_idx >= 0 && phi_idx < this->map_nPhi);
    if (
        can_do_cast && z_idx >= 0 && rho_idx < this->map_nRho && z_idx < this->map_nZ)
    {
        return true;
    }

    return false;
}

void awareness_map_cylindrical::clear_map()
{
    for (auto &cell : *this->map)
    {
        cell.is_occupied = false;
    }
    this->occupied_cell_idx.clear();
}


float awareness_map_cylindrical::get_odds(int diff, size_t r)
{
    if (r == 0)
    {
        r = 1;
    }
    float up = standard_ND(static_cast<float>(diff + 0.5) / sigma_in_dr(r));
    float down = standard_ND(static_cast<float>(diff - 0.5) / sigma_in_dr(r));
    // cout<<"get odds: "<<up<<" "<<down<<endl;
    float res = up - down < 0.001 ? 0.001 : up - down;
    res = res >= 0.999 ? 0.999 : res;
    return res;
    // return res / (1 - res);   //use p/(1-p) already
}


void awareness_map_cylindrical::update_hits(Vec3 p_l, Vec3I rpz_idx, size_t map_idx)
{

    vector<Vec3I> rpz_idx_l;
    int raycasting_z;
    double raycasting_rate = map->at(map_idx).raycasting_z_over_rho;
    float odd;
    Vec3I neighbor;

    // l2g_msg_hit_pts_l.emplace_back(p_l);
    // l2g_msg_hit_odds_l.emplace_back(get_odds_table[0+diff_range][rpz_idx[0]]);
    update_odds_hashmap(rpz_idx, get_odds_table[0 + diff_range][rpz_idx[0]]);
    // cout<<"added odds: "<<l2g_msg_hit_odds_l.back()<<endl;
    // if (noise_coe_ > 0)
    for (auto diff_r = 1;  diff_r < 3 * sigma_in_dr(rpz_idx[0]) && (rpz_idx[0] + diff_r < this->map_nRho); diff_r++)
    {
        raycasting_z = static_cast<int>(round(rpz_idx[2] + (diff_r * raycasting_rate)));
        odd = get_odds_table[diff_r + diff_range][rpz_idx[0]];
        if (0 <= raycasting_z && raycasting_z < map_nZ)
        {
            // l2g_msg_hit_pts_l.emplace_back(map->at(this->mapIdx(Vec3I(rpz_idx[0] + diff_r, rpz_idx[1], raycasting_z))).center_pt);
            // l2g_msg_hit_odds_l.emplace_back(odd);
            neighbor = {rpz_idx[0] + diff_r, rpz_idx[1], raycasting_z};
            update_odds_hashmap(neighbor, odd);
        }
        odd = get_odds_table[-diff_r + diff_range][rpz_idx[0]];
        raycasting_z = static_cast<int>(round(rpz_idx[2] - (diff_r * raycasting_rate)));
        if (0 <= raycasting_z && raycasting_z < map_nZ)
        {
            // l2g_msg_hit_pts_l.emplace_back(map->at(this->mapIdx(Vec3I(rpz_idx[0] - diff_r, rpz_idx[1], raycasting_z))).center_pt);
            // l2g_msg_hit_odds_l.emplace_back(odd);
            neighbor = {rpz_idx[0] - diff_r, rpz_idx[1], raycasting_z};
            update_odds_hashmap(neighbor, odd);
        }
        // cout<<"added odds other: "<<l2g_msg_hit_odds_l.back()<<endl;
    }
}

void awareness_map_cylindrical::input_pc_pose(const vector<Vec3>& PC_s, const SE3& T_wb)
{
    const SE3 T_ws = T_wb * T_bs;
    pcl_w.clear();
    pcl_w.reserve(PC_s.size());
    for (const auto& p_s : PC_s)
        pcl_w.emplace_back(T_ws * p_s);
    input_pc_reg(T_wb);
}

void awareness_map_cylindrical::input_pc_reg(const SE3& T_wb)
{
    hit_idx_odds_hashmap.clear();
    miss_idx_set.clear();
    in_range_flag_list.clear();
    std::fill(counted_ray_misses.begin(), counted_ray_misses.end(), false);
    T_wa = SE3(SO3(Quaterniond(1, 0, 0, 0)), T_wb.translation());

    for (const auto& p_w : pcl_w)
    {
        const Vec3 p_l = p_w - T_wb.translation();
        Vec3I rpz_idx;
        bool can_do_cast;
        const bool inside_range = xyz2RhoPhiZwithBoderCheck(p_l, rpz_idx, can_do_cast);
        in_range_flag_list.emplace_back(inside_range);
        if (inside_range && apply_odds_fusion_)
            update_hits(p_l, rpz_idx, mapIdx(rpz_idx));
        if (!can_do_cast || !visibility_check)
            continue;

        const int end_r = rpz_idx[0];
        const double end_z = rpz_idx[2];
        const double raycasting_rate = inside_range
            ? map->at(mapIdx(rpz_idx)).raycasting_z_over_rho
            : (end_r > 0 ? (end_z - map_center_z_idx) / end_r : 0.0);
        const int clipped_r = std::min(end_r, map_nRho - 1);
        const double clipped_z = std::round(end_z - (end_r - clipped_r) * raycasting_rate);
        for (int r = clipped_r - 1; r > 0; --r)
        {
            const double z = std::round(clipped_z - (clipped_r - r) * raycasting_rate);
            if (z < 0 || z >= map_nZ)
                continue;
            const size_t cell = mapIdx(r, rpz_idx[1], static_cast<int>(z));
            if (!counted_ray_misses.empty())
            {
                if (counted_ray_misses[cell])
                    continue;
                counted_ray_misses[cell] = true;
            }
            miss_idx_set.emplace_back(cell);
        }
    }
}
