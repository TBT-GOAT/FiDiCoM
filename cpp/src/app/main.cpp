
// include standards
#include <iostream>
#include <chrono>
#include <filesystem>
#include <atomic>

// include openMP
#include <omp.h>

// include pagmo
#include <pagmo/pagmo.hpp>

// include nlohmann-json
#include <nlohmann/json.hpp>
using json = nlohmann::json;

// include CGAL library
#include <CGAL/create_offset_polygons_2.h>

// include util
#include "core/util/std_vector_util.h"

// include network
#include "core/net/rDn_2.h"
#include "core/net/rDn_3.h"

// include Simukated Anealing
#include "domain/flp/SA.h"

// include FLP
#include "domain/flp/net_wp.h"
#include "domain/flp/wp_SA.h"
#include "domain/flp/net_fslp.h"
#include "domain/flp/fslp_SA.h"
#include "domain/flp/net_sgflp.h"
#include "domain/flp/sgflp_SA.h"

// include WTSN
#include "domain/wtsn/pedestrian.h"
#include "domain/wtsn/edge_2_wtsn.h"
#include "domain/wtsn/rDn_2_wtsn.h"
#include "domain/wtsn/simulator_wtsn.h"

// include project
#include "project/TRF_SI_2025/simulation_msu.h"


int main(int argc, char *argv[]) {

    int mode;
    if (argc > 1) {
        mode = std::stoi(argv[1]);
    } else {
        mode = 0;
    }

    switch (mode) {
        case 1: {
            //** 2次元 **//   
            // 対象領域の読み込み
            Polygon_2 domain_2;
        
            
            std::string domain_2_f_path {"/home/workspace/data/domain_2.cin"};
            domain_2 = Net_2::read_domain(domain_2_f_path);
        
            // ランダムドロネー網の初期化
            std::cout << "initializing" << std::endl;
            rDn_2 rdn_2(10000, domain_2);
            rdn_2.initialize();
        
            // 障害物の読み込み
            std::string obstacle_2_f_path("/home/workspace/data/obstacles_2.cin");
            std::vector<std::shared_ptr<Obstacle_2>> obstacle_2_ptrs = Obstacle_2::read_obstacles(obstacle_2_f_path);
            std::vector<std::shared_ptr<Obstacle_2>> domain_2_ptrs = Obstacle_2::convert_polygon(domain_2, 
                                                                                            false, 
                                                                                            false, 
                                                                                            true, 
                                                                                            Obstacle_2::DOMAIN_NAME);
            obstacle_2_ptrs.insert(obstacle_2_ptrs.end(), domain_2_ptrs.begin(), domain_2_ptrs.end());

            // 障害物との交差判定
            std::cout << "disconnecting" << std::endl;
            rdn_2.disconnect_edges(obstacle_2_ptrs);
        
            // ネットワークの書き出し
            std::string node_2_f_path {"/home/workspace/data/nodes_2.cout"};
            std::string edge_2_f_path {"/home/workspace/data/edges_2.cout"};
            std::string adjacency_2_f_path {"/home/workspace/data/adjacency_2.cout"};
            std::string cell_2_f_path {"/home/workspace/data/cells_2.cout"};
        
            rdn_2.write_nodes(node_2_f_path);
            rdn_2.write_edges(edge_2_f_path);
            rdn_2.write_adjacency(adjacency_2_f_path, Net_2::MODE_VISIBILITY);
            rdn_2.write_cells(cell_2_f_path);
        
            // 最短経路木の書き出し
            std::cout << "calculating shortest path tree" << std::endl;
            Point_2 p_2 (40000.0, 30000.0);
            Point_2 q_2 (0.0, 0.0);
            Net_2::vertex_descriptor vantage_node_2 = rdn_2.find_nearest_node(p_2);
            Net_2::vertex_descriptor origin_node_2 = rdn_2.find_nearest_node(q_2);
        
            std::vector<std::pair<Net_2::vertex_descriptor, double>> spt_v_2 = rdn_2.calculate_shortest_path_tree(vantage_node_2, Net_2::MODE_VISIBILITY, true, true);
            
            std::ofstream f_2("/home/workspace/data/spt_visibility_2.cout");
            for (size_t i {0}; i < spt_v_2.size(); ++i) {
                f_2 << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << i << " " << spt_v_2.at(i).first << " " << spt_v_2.at(i).second << std::endl;
            }
        
            std::vector<std::pair<Net_2::vertex_descriptor, double>> spt_r_2 = rdn_2.calculate_shortest_path_tree(origin_node_2, Net_2::MODE_ROUTE, true, true);
            
            std::ofstream g_2("/home/workspace/data/spt_route_2.cout");
            for (size_t i {0}; i < spt_r_2.size(); ++i) {
                g_2 << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << i << " " << spt_r_2.at(i).first << " " << spt_r_2.at(i).second << std::endl;
            }
        
            // 可視ノードの書き出し
            std::cout << "calculating visibility" << std::endl;
            std::unordered_set<Net_2::vertex_descriptor> visible_vertices_2 = rdn_2.calculate_visible_vertices(p_2, {}, 50000.0);
        
            std::ofstream h_2("/home/workspace/data/visible_nodes_2.cout");
            for (const auto& v_2 : visible_vertices_2) {
                h_2 << v_2 << " ";
            }
        
            // ビジョンの書き出し
            std::cout << "calculating panoramic_vision" << std::endl;
            std::unordered_map<std::string, std::vector<std::pair<Point_2, Point_2>>> panoramic_vision_2;
            panoramic_vision_2 = rdn_2.calculate_panoramic_vision(p_2);
            
            std::ofstream j_2("/home/workspace/data/panoramic_vision_2.cout");
            for (const auto& entry : panoramic_vision_2) {
                j_2 << "#" << entry.first << std::endl;
                for (const auto& cell : entry.second) {
                    j_2 << cell.first.x() << "," << cell.first.y() << " ";
                    j_2 << cell.second.x() << "," << cell.second.y() << " ";
                    j_2 << std::endl;
                }
                j_2 << std::endl;
            }
        
            // 到達可能なノードの書き出し
            std::cout << "calculating reachability" << std::endl;
            std::vector<Net_2::vertex_descriptor> prohibited_vertices={};
            std::unordered_set<Net_2::vertex_descriptor> reachable_vertices_2 = rdn_2.calculate_reachable_vertices(p_2, prohibited_vertices, 1000.0);
        
            std::ofstream i_2("/home/workspace/data/reachable_nodes_2.cout");
            for (const auto& v : reachable_vertices_2) {
                i_2 << v << " ";
            }

            break;
        }
        case 2: {
            //** 3次元 **//
            std::string base_path = std::filesystem::canonical(".").string() + "/data/AIJ2025/3D/";

            // 対象領域の読み込み
            Polyhedron_3 domain_3;

            std::string domain_3_f_path {base_path+"domain_3.stl"};
            domain_3 = Net_3::read_domain(domain_3_f_path);

            // ランダムドロネー網の初期化
            std::cout << "initializing" << std::endl;
            rDn_3 rdn_3(100000, domain_3);
            rdn_3.initialize();

            // 障害物の読み込み
            // std::string obstacle_3_f_path(base_path+"obstacles_3.stl");
            // std::vector<std::shared_ptr<Obstacle_3>> obstacle_3_ptrs = Obstacle_3::read_obstacles(obstacle_3_f_path, 
            //                                                                                     false, 
            //                                                                                     false, 
            //                                                                                     false);
            
            std::vector<std::shared_ptr<Obstacle_3>> obstacle_3_ptrs;
            for (size_t i {1}; i < 37; ++i) {
                std::string obstacle_3_f_path(base_path + "o" + std::to_string(i) + ".stl");
                std::vector<std::shared_ptr<Obstacle_3>> obstacle_3_ptrs_tmp = Obstacle_3::read_obstacles(obstacle_3_f_path, 
                                                                                                        false, 
                                                                                                        false, 
                                                                                                        false);
                obstacle_3_ptrs.insert(obstacle_3_ptrs.end(), obstacle_3_ptrs_tmp.begin(), obstacle_3_ptrs_tmp.end());
            }

            
            std::vector<std::shared_ptr<Obstacle_3>> domain_3_ptrs = Obstacle_3::convert_polyhedron(domain_3, 
                                                                                                false, 
                                                                                                false, 
                                                                                                true, 
                                                                                                Obstacle_3::DOMAIN_NAME);

            obstacle_3_ptrs.insert(obstacle_3_ptrs.end(), domain_3_ptrs.begin(), domain_3_ptrs.end());

            // 障害物との交差判定
            std::cout << "disconnecting" << std::endl;
            rdn_3.disconnect_edges(obstacle_3_ptrs);    

            // ネットワークの書き出し
            std::string node_3_f_path {base_path+"nodes_3.cout"};
            std::string edge_3_f_path {base_path+"edges_3.cout"};
            std::string adjacency_3_f_path {base_path+"adjacency_3.cout"};

            rdn_3.write_nodes(node_3_f_path);
            rdn_3.write_edges(edge_3_f_path);
            rdn_3.write_adjacency(adjacency_3_f_path, Net_3::MODE_VISIBILITY);

            // 最短経路木の書き出し
            std::cout << "calculating shortest path tree" << std::endl;
            // Point_3 p_3 (7000, 2000, -2000);
            Point_3 p_3 (50000, 50000, 25000);
            Net_3::vertex_descriptor vantage_node_3 = rdn_3.find_nearest_node(p_3);

            std::vector<std::pair<Net_3::vertex_descriptor, double>> spt_v_3 = rdn_3.calculate_shortest_path_tree(vantage_node_3, Net_3::MODE_VISIBILITY, true, true);
            
            std::ofstream f_3(base_path+"spt_visibility_3.cout");
            for (size_t i {0}; i < spt_v_3.size(); ++i) {
                f_3 << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << i << " " << spt_v_3.at(i).first << " " << spt_v_3.at(i).second << std::endl;
            }

            // 可視ノードの書き出し
            std::cout << "calculating visibility" << std::endl;
            std::chrono::high_resolution_clock::time_point start_time = std::chrono::high_resolution_clock::now();
            std::unordered_set<Net_3::vertex_descriptor> visible_vertices_3 = rdn_3.calculate_visible_vertices(p_3);//, 10000.0);
            std::chrono::high_resolution_clock::time_point end_time = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
            std::cout << duration << " milisec" << std::endl;
            
            std::vector<std::shared_ptr<Node_3>> visible_node_3_ptrs;

            std::ofstream h_3(base_path+"visible_nodes_3.cout");
            for (const auto& v : visible_vertices_3) {
                h_3 << v << " ";
                visible_node_3_ptrs.push_back(rdn_3[v]);
            }

            std::string cell_3_f_path {base_path+"visible_cells_3.stl"};
            rdn_3.write_cells(cell_3_f_path, visible_node_3_ptrs);

            // ビジョンの書き出し
            std::cout << "calculating panoramic_vision" << std::endl;
            std::unordered_map<std::string, std::vector<std::vector<Point_on_sphere_3>>> panoramic_vision_3;
            panoramic_vision_3 = rdn_3.calculate_panoramic_vision(p_3, std::numeric_limits<double>::max(), 100000.0);
            
            std::ofstream j_3(base_path+"panoramic_vision_3.cout");
            for (const auto& entry : panoramic_vision_3) {
                j_3 << "#" << entry.first << std::endl;
                for (const auto& cell : entry.second) {
                    for (const auto& point : cell) {
                        j_3 << point.x() << "," << point.y() << "," << point.z() << " ";
                    }
                    j_3 << std::endl;
                }
                j_3 << std::endl;
            }

            // 到達可能なノードの書き出し
            std::cout << "calculating reachability" << std::endl;
            std::unordered_set<Net_3::vertex_descriptor> reachable_vertices_3 = rdn_3.calculate_reachable_vertices(p_3, {}, 10000.0);

            std::ofstream i_3(base_path+"reachable_nodes_3.cout");
            for (const auto& v : reachable_vertices_3) {
                i_3 << v << " ";
            }

            break;
        }
        case 3: {
            //** Weber Problem のテスト **//
            Random_Engine::set_seed(25);

            // 対象領域の読み込み
            Polygon_2 domain_2_wp;

            std::string domain_2_wp_f_path {"/home/builder/workspace/data/domain_2_fslp.cin"};
            domain_2_wp = Net_2::read_domain(domain_2_wp_f_path);

            // ランダムドロネー網の初期化
            std::cout << "initializing" << std::endl;
            rDn_2 rdn_2_wp(10000, domain_2_wp);
            rdn_2_wp.initialize();

            // 障害物の読み込み
            std::string obstacle_2_wp_f_path("/home/builder/workspace/data/obstacles_2_fslp.cin");
            std::vector<std::shared_ptr<Obstacle_2>> obstacle_2_wp_ptrs = Obstacle_2::read_obstacles(obstacle_2_wp_f_path);
            std::vector<std::shared_ptr<Obstacle_2>> domain_2_wp_ptrs = Obstacle_2::convert_polygon(domain_2_wp, 
                                                                                            false, 
                                                                                            false, 
                                                                                            true, 
                                                                                            Obstacle_2::DOMAIN_NAME);
            obstacle_2_wp_ptrs.insert(obstacle_2_wp_ptrs.end(), domain_2_wp_ptrs.begin(), domain_2_wp_ptrs.end());

            // 障害物との交差判定
            std::cout << "disconnecting" << std::endl;
            rdn_2_wp.disconnect_edges(obstacle_2_wp_ptrs);

            // ソルバの設定
            typedef std::vector<Net_2::vertex_descriptor> Facilities;

            std::shared_ptr<Net_2> rdn_2_wp_ptr = std::make_shared<rDn_2>(rdn_2_wp);
            Net_WP net_wp(rdn_2_wp_ptr);
            Point_2 inner_point(0.0, 0.0);
            size_t facility_num {16};
            size_t sign_num {0};
            std::vector<Point_2> anchors {Point_2(0.0, 0.0)};
            net_wp.set_demands(inner_point);
            net_wp.initialize_facilities(facility_num);
        
            Facilities initial_solution = net_wp.get_facilities();

            std::shared_ptr<WP_SA> solver_ptr = std::make_shared<WP_SA>(net_wp);
            size_t mode = WP_SA::MODE_MINSUM;
            bool show_progress = true;

            Simulated_Annealing<Facilities> sa(
                1000.0,                              // 初期温度
                0.999,                              // 冷却率
                5000,                              // 最大反復回数
                [solver_ptr, mode](const Facilities& solution){
                    return solver_ptr->evaluate_function(solution, mode);
                }, 
                [solver_ptr](const Facilities& current_solution){
                    return solver_ptr->generate_neighbor_function_without_jump(current_solution);
                }
            );

            // 求解
            std::cout << "Initial" << std::endl;
            std::cout << "Facility" << std::endl;
            for (const auto& facility : initial_solution) {
                Node_2 facility_node = *((*(solver_ptr->net_wp.net_ptr))[facility]);
                std::cout << facility_node.x() << "," << facility_node.y() << ",0.0" << std::endl;
            }

            Facilities best_solution = sa.solve(initial_solution, show_progress);

            std::cout << "WP Solved" << std::endl;
            std::cout << "Facility" << std::endl;
            for (const auto& facility : best_solution) {
                Node_2 facility_node = *((*(solver_ptr->net_wp.net_ptr))[facility]);
                std::cout << facility_node.x() << "," << facility_node.y() << ",0.0" << std::endl;
            }

            break;
        }
        case 4: {
            //** Facility-Sign Location Problem のテスト1 **//
            Random_Engine::set_seed(25);

            // 対象領域の読み込み
            Polygon_2 domain_2_fslp;

            std::string domain_2_fslp_f_path {"/home/builder/workspace/data/domain_2_fslp.cin"};
            domain_2_fslp = Net_2::read_domain(domain_2_fslp_f_path);

            // ランダムドロネー網の初期化
            std::cout << "initializing" << std::endl;
            rDn_2 rdn_2_fslp(1000, domain_2_fslp);
            rdn_2_fslp.initialize();

            // 障害物の読み込み
            std::string obstacle_2_fslp_f_path("/home/builder/workspace/data/obstacles_2_fslp.cin");
            std::vector<std::shared_ptr<Obstacle_2>> obstacle_2_fslp_ptrs = Obstacle_2::read_obstacles(obstacle_2_fslp_f_path);
            std::vector<std::shared_ptr<Obstacle_2>> domain_2_fslp_ptrs = Obstacle_2::convert_polygon(domain_2_fslp, 
                                                                                            false, 
                                                                                            false, 
                                                                                            true, 
                                                                                            Obstacle_2::DOMAIN_NAME);
            obstacle_2_fslp_ptrs.insert(obstacle_2_fslp_ptrs.end(), domain_2_fslp_ptrs.begin(), domain_2_fslp_ptrs.end());

            // 障害物との交差判定
            std::cout << "disconnecting" << std::endl;
            rdn_2_fslp.disconnect_edges(obstacle_2_fslp_ptrs);

            // ソルバの設定
            typedef std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> Facilities_Signs_Pair;
            
            std::shared_ptr<Net_2> rdn_2_fslp_ptr = std::make_shared<rDn_2>(rdn_2_fslp);
            Net_FSLP net_fslp(rdn_2_fslp_ptr);
            net_fslp.set_visible_length(std::sqrt(2)*10000/3);
            Point_2 inner_point(25000.000,25000.000);
            std::vector<Point_2> facility_points {Point_2(8333.333,8333.333), 
                                                Point_2(41666.667,8333.333), 
                                                Point_2(25000.000,25000), 
                                                Point_2(8333.333,41666.667), 
                                                Point_2(41666.667,41666.667)};
            std::vector<Point_2> sign_points {Point_2(25000.000,8333.333), 
                                                Point_2(8333.333,25000.000), 
                                                Point_2(41666.667,25000.000), 
                                                Point_2(25000.000,41666.667)};
            std::vector<Point_2> anchors {Point_2(2500.000,8333.333,0.000)};

            net_fslp.set_demands(inner_point);

            std::ofstream file0("/home/builder/workspace/data/demands_fslp.cout");
            std::cout << "Demands" << std::endl;
            for (const auto& demand : net_fslp.get_demands()) {
                file0 << (*(net_fslp.net_ptr))[demand]->x() << "," << (*(net_fslp.net_ptr))[demand]->y() << "," << 0.0 << std::endl;
            }

            net_fslp.initialize_facilities(facility_points);
            net_fslp.initialize_signs(sign_points);
            net_fslp.initialize_anchors(anchors);

            net_fslp.build_trees();
            net_fslp.build_assignments();


            std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> facility_assignment_to_demand = net_fslp.get_facility_assignment_to_demand();
            
            std::ofstream file1a("/home/builder/workspace/data/facility_assignment_to_demand.cout");
            for (const auto& [demand, facility] : facility_assignment_to_demand) {
                if (demand == facility) continue;

                file1a << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << "line "
                << (*(net_fslp.net_ptr))[demand]->x() << "," << (*(net_fslp.net_ptr))[demand]->y() << ",0.0" << " "
                << (*(net_fslp.net_ptr))[facility]->x() << "," << (*(net_fslp.net_ptr))[facility]->y() << ",0.0" << " " << std::endl;
            }

            std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> sign_assignment_to_demand = net_fslp.get_sign_assignment_to_demand();
            
            std::ofstream file1b("/home/builder/workspace/data/sign_assignment_to_demand.cout");
            for (const auto& [demand, sign] : sign_assignment_to_demand) {
                if (demand == sign) continue;

                file1b << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << "line "
                << (*(net_fslp.net_ptr))[demand]->x() << "," << (*(net_fslp.net_ptr))[demand]->y() << ",0.0" << " "
                << (*(net_fslp.net_ptr))[sign]->x() << "," << (*(net_fslp.net_ptr))[sign]->y() << ",0.0" << " " << std::endl;
            }

            std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> facility_assignment_to_sign = net_fslp.get_facility_assignment_to_sign();
            
            std::ofstream file1c("/home/builder/workspace/data/facility_assignment_to_sign.cout");
            for (const auto& [facility, sign] : facility_assignment_to_sign) {
                if (facility == sign) continue;

                file1c << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << "line "
                << (*(net_fslp.net_ptr))[facility]->x() << "," << (*(net_fslp.net_ptr))[facility]->y() << ",0.0" << " "
                << (*(net_fslp.net_ptr))[sign]->x() << "," << (*(net_fslp.net_ptr))[sign]->y() << ",0.0" << " " << std::endl;
            }

            std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> facility_assignment_to_anchor = net_fslp.get_facility_assignment_to_anchor();
            
            std::ofstream file1d("/home/builder/workspace/data/facility_assignment_to_anchor.cout");
            for (const auto& [facility, anchor] : facility_assignment_to_anchor) {
                if (facility == anchor) continue;

                file1d << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << "line "
                << (*(net_fslp.net_ptr))[facility]->x() << "," << (*(net_fslp.net_ptr))[facility]->y() << ",0.0" << " "
                << (*(net_fslp.net_ptr))[anchor]->x() << "," << (*(net_fslp.net_ptr))[anchor]->y() << ",0.0" << " " << std::endl;
            }

            std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> anchor_assignment_to_demand = net_fslp.get_anchor_assignment_to_demand();
            
            std::ofstream file1e("/home/builder/workspace/data/anchor_assignment_to_demand.cout");
            for (const auto& [anchor, demand] : anchor_assignment_to_demand) {
                if (anchor == demand) continue;

                file1e << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << "line "
                << (*(net_fslp.net_ptr))[anchor]->x() << "," << (*(net_fslp.net_ptr))[anchor]->y() << ",0.0" << " "
                << (*(net_fslp.net_ptr))[demand]->x() << "," << (*(net_fslp.net_ptr))[demand]->y() << ",0.0" << " " << std::endl;
            }


            std::string node_2_fslp_f_path {"/home/builder/workspace/data/nodes_2_fslp.cout"};
            net_fslp.net_ptr->write_nodes(node_2_fslp_f_path);


            std::unordered_map<Net_2::vertex_descriptor, 
                               std::vector<std::pair<Net_2::vertex_descriptor, double>>
            > facility_coverage_trees = net_fslp.get_facility_coverage_trees();
            for (const auto& [facility, coverage_tree] : facility_coverage_trees) {
                std::ofstream file1("/home/builder/workspace/data/facility_coverage_tree_" + std::to_string(facility) + ".cout");
                for (size_t i {0}; i < coverage_tree.size(); ++i) {
                    file1 << std::scientific 
                    << std::setprecision(std::numeric_limits<double>::max_digits10) 
                    << i << " " << coverage_tree.at(i).first << " " << coverage_tree.at(i).second << std::endl;
                }
            }


            std::vector<std::pair<Net_2::vertex_descriptor, double>> facility_shortest_path_tree = net_fslp.get_facility_shortest_path_tree();
            
            std::ofstream file2("/home/builder/workspace/data/facility_shortest_path_tree.cout");
            for (size_t i {0}; i < facility_shortest_path_tree.size(); ++i) {
                file2 << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << i << " " << facility_shortest_path_tree.at(i).first << " " << facility_shortest_path_tree.at(i).second << std::endl;
            }


            std::unordered_map<Net_2::vertex_descriptor, 
                               std::vector<std::pair<Net_2::vertex_descriptor, double>>
            > sign_coverage_trees = net_fslp.get_sign_coverage_trees();
            for (const auto& [sign, coverage_tree] : sign_coverage_trees) {
                std::ofstream file3("/home/builder/workspace/data/sign_coverage_tree_" + std::to_string(sign) + ".cout");
                for (size_t i {0}; i < coverage_tree.size(); ++i) {
                    file3 << std::scientific 
                    << std::setprecision(std::numeric_limits<double>::max_digits10) 
                    << i << " " << coverage_tree.at(i).first << " " << coverage_tree.at(i).second << std::endl;
                }
            }


            std::vector<std::pair<Net_2::vertex_descriptor, double>> anchor_shortest_path_tree = net_fslp.get_anchor_shortest_path_tree();
            
            std::ofstream file4("/home/builder/workspace/data/anchor_shortest_path_tree.cout");
            for (size_t i {0}; i < anchor_shortest_path_tree.size(); ++i) {
                file4 << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << i << " " << anchor_shortest_path_tree.at(i).first << " " << anchor_shortest_path_tree.at(i).second << std::endl;
            }


            std::vector<Point_2> test_demands {Point_2(5000.000,8333.333), 
                                               Point_2(45000.000,8333.333), 
                                               Point_2(25000.000,16666.667), 
                                               Point_2(8333.333,38333.333), 
                                               Point_2(41666.667,38333.333)};

            for (const auto& test_demand : test_demands) {
                std::cout << "\ntest " << test_demand << std::endl;
                Net_2::vertex_descriptor test_demand_vertex = net_fslp.search_nearest_demand(test_demand);
                std::cout << "test demand position " << (*(net_fslp.net_ptr))[test_demand_vertex]->x() << "," << (*(net_fslp.net_ptr))[test_demand_vertex]->y() << ",0.0" << std::endl;
                std::pair<size_t, double> test_demand_cost = net_fslp.calculate_cost(test_demand_vertex);
                std::cout << "pattern " << test_demand_cost.first << ", cost " << test_demand_cost.second << std::endl;
            }

            break;
        }
        case 5: {
            //** Facility-Sign Location Problem のテスト2 **//
            Random_Engine::set_seed(17);

            // 対象領域の読み込み
            Polygon_2 domain_2_fslp;

            std::string domain_2_fslp_f_path {"/home/builder/workspace/data/domain_2_fslp.cin"};
            domain_2_fslp = Net_2::read_domain(domain_2_fslp_f_path);

            // ランダムドロネー網の初期化
            std::cout << "initializing" << std::endl;
            rDn_2 rdn_2_fslp(10000, domain_2_fslp);
            rdn_2_fslp.initialize();

            // 障害物の読み込み
            std::string obstacle_2_fslp_f_path("/home/builder/workspace/data/obstacles_2_fslp.cin");
            std::vector<std::shared_ptr<Obstacle_2>> obstacle_2_fslp_ptrs = Obstacle_2::read_obstacles(obstacle_2_fslp_f_path);
            std::vector<std::shared_ptr<Obstacle_2>> domain_2_fslp_ptrs = Obstacle_2::convert_polygon(domain_2_fslp, 
                                                                                                false, 
                                                                                                false, 
                                                                                                true, 
                                                                                                Obstacle_2::DOMAIN_NAME);
            obstacle_2_fslp_ptrs.insert(obstacle_2_fslp_ptrs.end(), domain_2_fslp_ptrs.begin(), domain_2_fslp_ptrs.end());

            // 障害物との交差判定
            std::cout << "disconnecting" << std::endl;
            rdn_2_fslp.disconnect_edges(obstacle_2_fslp_ptrs);

            // ソルバの設定
            typedef std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> Facilities_Signs_Pair;
            
            std::shared_ptr<Net_2> rdn_2_fslp_ptr = std::make_shared<rDn_2>(rdn_2_fslp);
            Net_FSLP net_fslp(rdn_2_fslp_ptr);
            Point_2 inner_point(25000.0, 25000.0);
            size_t facility_num {9};
            size_t sign_num {12};
            std::vector<Point_2> anchors {Point_2(25000.0, 25000.0)};
            double visible_length = std::sqrt(2)*10000/3;
            
            net_fslp.set_visible_length(visible_length);
            net_fslp.set_demands(inner_point);
            net_fslp.initialize_facilities(facility_num);
            net_fslp.initialize_signs(sign_num);
            net_fslp.initialize_anchors(anchors);

            Facilities_Signs_Pair initial_solution = std::make_pair(net_fslp.get_facilities(), net_fslp.get_signs());

            std::shared_ptr<FSLP_SA> solver_ptr = std::make_shared<FSLP_SA>(net_fslp);
            size_t mode = FSLP_SA::MODE_MINSUM;
            bool show_progress = true;
            bool logging = true;
            std::ofstream log_file("/home/builder/workspace/data/log_fslp.cout");

            Simulated_Annealing<Facilities_Signs_Pair> sa(
                1000.0,     // 初期温度
                0.999,      // 冷却率
                2000,       // 最大反復回数
                [solver_ptr, mode](const Facilities_Signs_Pair solution){
                    return solver_ptr->evaluate_function(solution, mode);
                }, 
                [solver_ptr](const Facilities_Signs_Pair& current_solution){
                    return solver_ptr->generate_neighbor_function_with_jump(current_solution);
                }
            );

            // 求解
            std::cout << "Initial" << std::endl;
            std::cout << "Facility" << std::endl;
            for (const auto& facility : initial_solution.first) {
                Node_2 facility_node = *((*(solver_ptr->net_fslp.net_ptr))[facility]);
                std::cout << facility_node.x() << "," << facility_node.y() << ",0.0" << std::endl;
            }
            std::cout << "Sign" << std::endl;
            for (const auto& sign : initial_solution.second) {
                Node_2 sign_node = *((*(solver_ptr->net_fslp.net_ptr))[sign]);
                std::cout << sign_node.x() << "," << sign_node.y() << ",0.0" << std::endl;
            }
            std::cout << "Main Building" << std::endl;
            for (const auto& anchor : solver_ptr->net_fslp.get_anchors()) {
                Node_2 anchor_node = *((*(solver_ptr->net_fslp.net_ptr))[anchor]);
                std::cout << anchor_node.x() << "," << anchor_node.y() << ",0.0" << std::endl;
            }

            Facilities_Signs_Pair best_solution = sa.solve(initial_solution, show_progress, logging, &log_file);

            std::cout << "FSLP Solved" << std::endl;
            std::cout << "Facility" << std::endl;
            for (const auto& facility : best_solution.first) {
                Node_2 facility_node = *((*(solver_ptr->net_fslp.net_ptr))[facility]);
                std::cout << facility_node.x() << "," << facility_node.y() << ",0.0" << std::endl;
            }
            std::cout << "Sign" << std::endl;
            for (const auto& sign : best_solution.second) {
                Node_2 sign_node = *((*(solver_ptr->net_fslp.net_ptr))[sign]);
                std::cout << sign_node.x() << "," << sign_node.y() << ",0.0" << std::endl;
            }

            break;
        }
        case 6 :{
            struct OptimizationProblem {
                pagmo::vector_double fitness(const pagmo::vector_double &x) const {
                    double result = 0.0;
                    for (double xi : x) result += xi * xi; // ダミーの目的関数
                    return {result};
                }
            
                std::pair<pagmo::vector_double, pagmo::vector_double> get_bounds() const {
                    return {{0, 0, 0}, {1, 1, 1}}; // 例: 0～1 の範囲で選択
                }
            };

            std::cout << "pagmo" << std::endl;
            
            pagmo::problem prob{OptimizationProblem()};
            pagmo::algorithm algo{pagmo::pso(100)};  // 100個の粒子で最適化
            pagmo::population pop{prob, 50};  // 50個の候補解で開始
        
            pop = algo.evolve(pop);  // 最適化実行
        
            std::cout << "Best solution: " << pop.champion_x()[0] << "\n";
            
            break;
        }
        case 7: {
            //** Facility-Sign Location Problem の分析 **//
            std::string base_path = std::filesystem::canonical(".").string() + "/data/";
            typedef std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> Facilities_Signs_Pair;
            
            // 分析条件
            size_t trial_num {10};
            std::vector<size_t> facility_nums(9);
            std::iota(facility_nums.begin(), facility_nums.end(), 1);
            std::vector<size_t> sign_nums(10);
            std::iota(sign_nums.begin(), sign_nums.end(), 0);

            Point_2 inner_point(8333.333, 8333.333);
            std::vector<Point_2> anchors {inner_point};
            double visible_length = std::sqrt(2)*10000/3;

            double init_temperature = 1000.0;     // 初期温度
            double cooling_rate = 0.999;          // 冷却率
            double max_iter = 2000;               // 最大反復回数
            
            size_t mode = FSLP_SA::MODE_MINSUM;
            bool show_progress = false;
            bool logging = true;

            
            // 対象領域の読み込み
            Polygon_2 domain_2_fslp;

            std::string domain_2_fslp_f_path {base_path+"domain_2_fslp.cin"};
            domain_2_fslp = Net_2::read_domain(domain_2_fslp_f_path);
            
            // 障害物の読み込み
            std::string obstacle_2_fslp_f_path(base_path+"obstacles_2_fslp.cin");
            std::vector<std::shared_ptr<Obstacle_2>> obstacle_2_fslp_ptrs = Obstacle_2::read_obstacles(obstacle_2_fslp_f_path);
            std::vector<std::shared_ptr<Obstacle_2>> domain_2_fslp_ptrs = Obstacle_2::convert_polygon(domain_2_fslp, 
                                                                                                false, 
                                                                                                false, 
                                                                                                true, 
                                                                                                Obstacle_2::DOMAIN_NAME);
            obstacle_2_fslp_ptrs.insert(obstacle_2_fslp_ptrs.end(), domain_2_fslp_ptrs.begin(), domain_2_fslp_ptrs.end());

            // ランダムドロネー網の初期化
            rDn_2 rdn_2_fslp(10000, domain_2_fslp);
            rdn_2_fslp.initialize();

            // 障害物との交差判定
            rdn_2_fslp.disconnect_edges(obstacle_2_fslp_ptrs);

            std::shared_ptr<Net_2> rdn_2_fslp_ptr = std::make_shared<rDn_2>(rdn_2_fslp);


            // 分析
            for (const auto& facility_num : facility_nums) {
                for (const auto& sign_num : sign_nums) {

                    std::ofstream result_file(base_path+"result_fslp_" + std::to_string(mode) + "_"  + std::to_string(facility_num) + "_" + std::to_string(sign_num) + ".cout");

                    for (size_t trial {0}; trial < trial_num; trial++) {

                        Random_Engine::set_seed(trial);

                        // ソルバの設定                        
                        Net_FSLP net_fslp(rdn_2_fslp_ptr);
                        net_fslp.set_visible_length(visible_length);
                        net_fslp.set_demands(inner_point);
                        net_fslp.initialize_facilities(facility_num);
                        net_fslp.initialize_signs(sign_num);
                        net_fslp.initialize_anchors(anchors);

                        Facilities_Signs_Pair initial_solution = std::make_pair(net_fslp.get_facilities(), net_fslp.get_signs());

                        std::shared_ptr<FSLP_SA> solver_ptr = std::make_shared<FSLP_SA>(net_fslp);
                        std::string log_file_name = base_path+"log_fslp_" + std::to_string(mode) + "_" + std::to_string(trial) + "_" + std::to_string(facility_num) + "_" + std::to_string(sign_num) + ".cout";
                        std::ofstream log_file(log_file_name);

                        Simulated_Annealing<Facilities_Signs_Pair> sa(
                            init_temperature,    
                            cooling_rate,      
                            max_iter,       
                            [solver_ptr, mode](const Facilities_Signs_Pair solution){
                                return solver_ptr->evaluate_function(solution, mode);
                            }, 
                            [solver_ptr](const Facilities_Signs_Pair& current_solution){
                                return solver_ptr->generate_neighbor_function_with_jump(current_solution);
                            }
                        );

                        // 求解
                        Facilities_Signs_Pair best_solution = sa.solve(initial_solution, show_progress, logging, &log_file);

                        // 結果の記録
                        result_file << std::scientific 
                        << std::setprecision(std::numeric_limits<double>::max_digits10) 
                        << "trial: " << trial << std::endl
                        << "cost: " << solver_ptr->evaluate_function(best_solution, mode) << std::endl
                        << "facilities: " << std::endl;
                        for (const auto& facility : best_solution.first) {
                            Node_2 facility_node = *((*(solver_ptr->net_fslp.net_ptr))[facility]);
                            result_file << std::scientific 
                            << std::setprecision(std::numeric_limits<double>::max_digits10) 
                            << facility_node.x() << "," << facility_node.y() << ",0.0" << std::endl;
                        }
                        result_file << "signs: " << std::endl;
                        for (const auto& sign : best_solution.second) {
                            Node_2 sign_node = *((*(solver_ptr->net_fslp.net_ptr))[sign]);
                            result_file << std::scientific 
                            << std::setprecision(std::numeric_limits<double>::max_digits10) 
                            << sign_node.x() << "," << sign_node.y() << ",0.0" << std::endl;
                        }
                        result_file << "main building: " << std::endl;
                        for (const auto& anchor : solver_ptr->net_fslp.get_anchors()) {
                            Node_2 anchor_node = *((*(solver_ptr->net_fslp.net_ptr))[anchor]);
                            result_file << std::scientific 
                            << std::setprecision(std::numeric_limits<double>::max_digits10) 
                            << anchor_node.x() << "," << anchor_node.y() << ",0.0" << std::endl;
                        }
                        
                        result_file << std::endl;
                        
                        // 設定をもとに戻す
                        net_fslp.clear();

                    }
                }

            }

            break;

        }
        case 8: {
            //** Pedestrian のテスト **//
            const int NUM_SAMPLES = 1000000;  // サンプル数を多めに（100万回）
            std::vector<double> history (NUM_SAMPLES);

            try {
                Pedestrian pedestrian(-0.5);  // mu_coef = -1 → 平均1になるはず

                for (int i = 0; i < NUM_SAMPLES; ++i) {
                    pedestrian.change_pedestrian();
                    double coef = pedestrian.get_coef();
                    history.at(i) = coef;
                }

                std::sort(history.begin(), history.end());
                double empirical_median;
                if (NUM_SAMPLES % 2 == 0) {
                    empirical_median = (history[NUM_SAMPLES / 2 - 1] + history[NUM_SAMPLES / 2]) / 2.0;
                } else {
                    empirical_median = history[NUM_SAMPLES / 2];
                }
                
                std::cout << "Sample size       : " << NUM_SAMPLES << std::endl;
                std::cout << "Empirical median  : " << empirical_median << std::endl;
                std::cout << "Expected median     : 1.0" << std::endl;
        
            } catch (const std::exception& ex) {
                std::cerr << "Exception: " << ex.what() << std::endl;
            }
        }
        case 9: {
            //** 重み付き最短路のテスト **//

            // 乱数の種の設定
            Random_Engine::set_seed(17);

            // ランダムドロネー網の初期化
            std::cout << "initialize rDn" << std::endl;
            std::vector<Point_2> domain_2_vertices {{0.0, 0.0}, 
                                                    {180.0, 0.0}, 
                                                    {180.0, 105.0}, 
                                                    {0.0, 105.0}};
            Polygon_2 domain_2 = Polygon_2(domain_2_vertices.begin(), domain_2_vertices.end());
            std::vector<std::shared_ptr<Obstacle_2>> domain_2_ptrs = Obstacle_2::convert_polygon(domain_2, 
                                                                                                 false, 
                                                                                                 false, 
                                                                                                 true, 
                                                                                                 Obstacle_2::DOMAIN_NAME);
            
            rDn_2_WTSN rdn_2_wtsn(10000, domain_2);
            rdn_2_wtsn.initialize();
            
            // 障害物との交差判定
            std::cout << "cut edges intersecting obstacles" << std::endl;
            rdn_2_wtsn.disconnect_edges(domain_2_ptrs);

            // 重み付け
            std::cout << "weight edges" << std::endl;
            std::vector<Point_2> region_2_vertices {{0.0-50.0, 30.0}, 
                                                    {180.0+50.0, 30.0}, 
                                                    {180.0+50.0, 75.0}, 
                                                    {0.0-50.0, 75.0}};
            Polygon_2 region_2_polygon = Polygon_2(region_2_vertices.begin(), region_2_vertices.end());
            Weight_Passability_WTSN w_region_2 {2.0, 
                                                4, 
                                                15, 
                                                15};
            Region_2_WTSN region_2_wtsn {region_2_polygon, w_region_2};

            std::vector<std::shared_ptr<Region_2_WTSN>> region_ptrs {std::make_shared<Region_2_WTSN>(region_2_wtsn)};
            rdn_2_wtsn.weight_edges(region_ptrs);

            Net_2::edge_iterator eit, eit_end;
            for (boost::tie(eit, eit_end) = boost::edges(rdn_2_wtsn); eit != eit_end; ++eit) {
                double default_init_weight = std::dynamic_pointer_cast<Edge_2_WTSN>(rdn_2_wtsn[*eit])->access_weight_passability_wtsn().get_default_init_weight();
                std::cout << *eit << " " << default_init_weight << std::endl;
            }

            // シミュレータの定義
            std::cout << "setup simulator" << std::endl;
            std::shared_ptr<rDn_2_WTSN> rdn_2_wtsn_ptr = std::make_shared<rDn_2_WTSN>(rdn_2_wtsn);
            std::vector<Point_2> demand_points {{0.0, 0.0}, 
                                                {180.0, 105.0}};
            std::vector<std::vector<double>> demand_matrix {{0, 1}, 
                                                            {1, 0}};
            Simulator_WTSN simulator (domain_2, 
                                      rdn_2_wtsn_ptr, 
                                      demand_points, 
                                      demand_matrix);

            // // 最短路探索
            // std::cout << "claculate the shortest path tree" << std::endl;
            // std::deque<rDn_2_WTSN::vertex_descriptor> shortest_path;
            // shortest_path = simulator.calc_pedestrian_path(simulator.get_demand_nodes().at(0), 
            //                                                simulator.get_demand_nodes().at(1));
            
            // // 書き出し
            // std::cout << "output the result" << std::endl;
            // for (auto& vertex : shortest_path) {
            //     std::cout << (*simulator.get_net_ptr())[vertex]->x() << ","<< (*simulator.get_net_ptr())[vertex]->y() << ",0.0" << std::endl;
            // }

            // // 減衰
            // std::cout << "damp" << std::endl;
            // simulator.damp(shortest_path);
            // rDn_2_WTSN::edge_iterator eit, eit_end;
            // for (boost::tie(eit, eit_end) = boost::edges(rdn_2_wtsn); eit != eit_end; ++eit) {
            //     double c = std::dynamic_pointer_cast<Edge_2_WTSN>(rdn_2_wtsn[*eit])->access_weight_passability_wtsn().get_curr_count();
            //     if (c != 0) {
            //         std::cout << *eit << " " << c << std::endl;
            //     }
            // }

            // // 増幅
            // std::cout << "amp" << std::endl;
            // simulator.amp();
            // for (boost::tie(eit, eit_end) = boost::edges(rdn_2_wtsn); eit != eit_end; ++eit) {
            //     double c = std::dynamic_pointer_cast<Edge_2_WTSN>(rdn_2_wtsn[*eit])->access_weight_passability_wtsn().get_curr_count();
            //     if (c != 0) {
            //         std::cout << *eit << " " << c << std::endl;
            //     }
            // }

            // セットアップ
            simulator.setup(10, 
                            1000);
            
            // 実行
            std::cout << "execute simulation" << std::endl;
            simulator.run();

            // 記録
            std::cout << "record" << std::endl;
            std::ofstream config_file("/home/workspace/experiment_wtsn/config.json");
            simulator.save_config(config_file);
            config_file.close();

            std::ofstream log_file("/home/workspace/experiment_wtsn/log.csv");
            simulator.save_log(log_file);
            log_file.close();

            std::ofstream f {"/home/workspace/commands.txt"};
            for (auto& edge : simulator.get_living_edges()) {
                    std::shared_ptr<Node_2> s_ptr = (*simulator.get_net_ptr())[edge]->get_source_ptr();
                    std::shared_ptr<Node_2> t_ptr = (*simulator.get_net_ptr())[edge]->get_target_ptr();
                    f << "line" << std::endl;
                    f << s_ptr->x() << "," << s_ptr->y() << ",0.0" << std::endl;
                    f << t_ptr->x() << "," << t_ptr->y() << ",0.0" << std::endl;
            }         

        }
        case 10: {
            //** WTSNの性能評価実験テスト **//
            // ファイルの読み込み
            std::string file_path = "/home/workspace/data/experiment_wtsn/config_3.json";
            std::ifstream input_file(file_path);
            if (!input_file) {
                std::cerr << "Error opening file: " << file_path << std::endl;
                return EXIT_FAILURE;
            }
            nlohmann::json input_json;
            input_file >> input_json;
            input_file.close();

            // 需要点
            std::vector<Point_2> demand_points;
            for (const auto& point : input_json["node_coordinates"]) {
                demand_points.emplace_back(point[0], point[1]);
            }

            // 需要点のバウンディングボックス
            double xmin {std::numeric_limits<double>::max()};
            double xmax {std::numeric_limits<double>::lowest()};
            double ymin {std::numeric_limits<double>::max()};
            double ymax {std::numeric_limits<double>::lowest()};

            for (const auto& point : demand_points) {
                if (point.x() < xmin) xmin = point.x();
                if (point.x() > xmax) xmax = point.x();
                if (point.y() < ymin) ymin = point.y();
                if (point.y() > ymax) ymax = point.y();
            }

            Polygon_2 bbox;
            bbox.push_back(Point_2(xmin, ymin));
            bbox.push_back(Point_2(xmax, ymin));
            bbox.push_back(Point_2(xmax, ymax));
            bbox.push_back(Point_2(xmin, ymax));

            // domain
            double bbox_area = bbox.area();
            double offset_dist = std::sqrt(bbox_area) * 0.05;
            std::vector<boost::shared_ptr<Polygon_2>> offset_polygons = CGAL::create_exterior_skeleton_and_offset_polygons_2(offset_dist, bbox);
            Polygon_2 domain_2 = *(offset_polygons.at(0));

            // ランダムドロネー網
            rDn_2_WTSN rdn_2_wtsn(50000, domain_2);
            rdn_2_wtsn.initialize();

            // 障害物との交差判定
            std::vector<std::shared_ptr<Obstacle_2>> domain_2_ptrs = Obstacle_2::convert_polygon(domain_2, 
                                                                                                 false, 
                                                                                                 false, 
                                                                                                 true, 
                                                                                                 Obstacle_2::DOMAIN_NAME);
            rdn_2_wtsn.disconnect_edges(domain_2_ptrs);

            // 設定
            Random_Engine::set_seed(17);
            std::vector<double> init_weights {1.001, 1.01, 1.1, 1.2, 1.3, 1.4, 1.5, 2.0, 3.0, 4.0, 5.0};
            // std::reverse(init_weights.begin(), init_weights.end());
            std::vector<size_t> damp_required_counts {5, 10, 15};
            std::vector<size_t> amp_required_counts {15, 30, 45};

            size_t amp_count_standadizer = demand_points.size() * (demand_points.size() - 1);

            for (double init_weight : init_weights) {
                for (size_t damp_required_count : damp_required_counts) {
                    for (size_t amp_required_count : amp_required_counts) {
                        Weight_Passability_WTSN w_region_2 {init_weight, 
                                                            amp_count_standadizer, 
                                                            damp_required_count, 
                                                            amp_required_count};
                        Region_2_WTSN region_2_wtsn {w_region_2};
                        std::vector<std::shared_ptr<Region_2_WTSN>> region_ptrs {std::make_shared<Region_2_WTSN>(region_2_wtsn)};
                        rdn_2_wtsn.weight_edges(region_ptrs);

                        // シミュレータの定義
                        std::shared_ptr<rDn_2_WTSN> rdn_2_wtsn_ptr = std::make_shared<rDn_2_WTSN>(rdn_2_wtsn);
                        Simulator_WTSN simulator (domain_2, 
                                                rdn_2_wtsn_ptr, 
                                                "/home/workspace/data/experiment_wtsn/config_3.json");
                        
                        // セットアップ
                        simulator.setup(amp_count_standadizer, 
                                        1000);
                        
                        // 実行
                        simulator.run();

                        // 記録
                        std::ofstream config_file("/home/workspace/data/experiment_wtsn/config_3_.json");
                        simulator.save_config(config_file);
                        config_file.close();

                        std::ofstream log_file("/home/workspace/data/experiment_wtsn/log_3.csv");
                        simulator.save_log(log_file);
                        log_file.close();

                        std::ofstream f {"/home/workspace/wtsn_" + 
                                         std::to_string(init_weight) + 
                                         "_" +
                                         std::to_string(damp_required_count) + 
                                         "_" +
                                         std::to_string(amp_required_count) + 
                                         "_" + 
                                         ".txt"};
                        for (auto& point : demand_points) {
                            f << "point" << std::endl;
                            f << point.x() << "," << point.y() << ",0.0" << std::endl;
                        }
                        for (auto& edge : simulator.get_living_edges()) {
                            std::shared_ptr<Node_2> s_ptr = (*simulator.get_net_ptr())[edge]->get_source_ptr();
                            std::shared_ptr<Node_2> t_ptr = (*simulator.get_net_ptr())[edge]->get_target_ptr();
                            f << "line" << std::endl;
                            f << s_ptr->x() << "," << s_ptr->y() << ",0.0" << std::endl;
                            f << t_ptr->x() << "," << t_ptr->y() << ",0.0" << std::endl;
                        }   
                        
                        Net_2 simplified_network = simulator.simplify_wtsn();

                        std::ofstream g {"/home/workspace/result_network_" + 
                                         std::to_string(init_weight) + 
                                         "_" +
                                         std::to_string(damp_required_count) + 
                                         "_" +
                                         std::to_string(amp_required_count) + 
                                         "_" + 
                                         ".txt"};
                        Net_2::edge_iterator eit, eit_end;
                        for (boost::tie(eit, eit_end) = boost::edges(simplified_network); eit != eit_end; ++eit) {
                            auto src = boost::source(*eit, simplified_network);
                            auto tgt = boost::target(*eit, simplified_network);
                            auto src_p_ptr = simplified_network[src];
                            auto tgt_p_ptr = simplified_network[tgt];
                            g << "line" << std::endl;
                            g << src_p_ptr->x() << "," << src_p_ptr->y() << ",0.0" << std::endl;
                            g << tgt_p_ptr->x() << "," << tgt_p_ptr->y() << ",0.0" << std::endl;
                        }

                        if (!simulator.has_valid_result()) {
                            std::cout << std::scientific 
                                    << std::setprecision(std::numeric_limits<double>::max_digits10) 
                                    << init_weight << "," 
                                    << damp_required_count << "," 
                                    << amp_required_count << ","
                                    << "" << "," 
                                    << "" << std::endl;
                        } else {
                            double total_detour = simulator.calc_total_detour(simplified_network, true);
                            double total_length = simulator.calc_total_length(simplified_network);

                            std::cout << std::scientific 
                                    << std::setprecision(std::numeric_limits<double>::max_digits10) 
                                    << init_weight << "," 
                                    << damp_required_count << "," 
                                    << amp_required_count << ","
                                    << total_length << "," 
                                    << total_detour << std::endl;
                        }

                    }
                }
            }
            
        }
        case 11: {
            //** WTSNの性能評価実験 **//
            std::vector<size_t> case_nums {58};
            // for (size_t case_num {0}; case_num < 100; case_num++) {
            for (size_t case_num : case_nums) {
                // ファイルの読み込み
                std::string ifile_path = "/home/workspace/data/experiment_wtsn/terminal5/beta0.5/config_" + std::to_string(case_num) + ".json";
                std::ifstream input_file(ifile_path);
                if (!input_file) {
                    std::cerr << "Error opening file: " << ifile_path << std::endl;
                    continue;
                }
                nlohmann::json input_json;
                input_file >> input_json;
                input_file.close();

                std::string ofile_path = "/home/workspace/data/experiment_wtsn/terminal5/beta0.5/result_" + std::to_string(case_num) + ".csv";
                std::ofstream output_file(ofile_path, std::ios::app);

                // 需要点
                std::vector<Point_2> demand_points;
                for (const auto& point : input_json["node_coordinates"]) {
                    demand_points.emplace_back(point[0], point[1]);
                }

                // 需要点のバウンディングボックス
                double xmin {std::numeric_limits<double>::max()};
                double xmax {std::numeric_limits<double>::lowest()};
                double ymin {std::numeric_limits<double>::max()};
                double ymax {std::numeric_limits<double>::lowest()};

                for (const auto& point : demand_points) {
                    if (point.x() < xmin) xmin = point.x();
                    if (point.x() > xmax) xmax = point.x();
                    if (point.y() < ymin) ymin = point.y();
                    if (point.y() > ymax) ymax = point.y();
                }

                Polygon_2 bbox;
                bbox.push_back(Point_2(xmin, ymin));
                bbox.push_back(Point_2(xmax, ymin));
                bbox.push_back(Point_2(xmax, ymax));
                bbox.push_back(Point_2(xmin, ymax));

                // domain
                double bbox_area = bbox.area();
                double offset_dist = std::sqrt(bbox_area) * 0.05;
                std::vector<boost::shared_ptr<Polygon_2>> offset_polygons = CGAL::create_exterior_skeleton_and_offset_polygons_2(offset_dist, bbox);
                Polygon_2 domain_2 = *(offset_polygons.at(0));

                // ランダムドロネー網
                rDn_2_WTSN rdn_2_wtsn(50000, domain_2);
                rdn_2_wtsn.initialize();

                // 障害物との交差判定
                std::vector<std::shared_ptr<Obstacle_2>> domain_2_ptrs = Obstacle_2::convert_polygon(domain_2, 
                                                                                                    false, 
                                                                                                    false, 
                                                                                                    true, 
                                                                                                    Obstacle_2::DOMAIN_NAME);
                rdn_2_wtsn.disconnect_edges(domain_2_ptrs);

                // 設定
                std::uniform_int_distribution<size_t> seed_dist(0, SIZE_MAX);
                size_t trial_num {3};
                // std::vector<double> init_weights {1.001, 1.005, 1.01, 1.1, 1.25, 1.5, 2.0, 2.5, 4.0};
                // std::vector<double> init_weights {1.05, 1.2, 1.75, 3.0, 5.0};
                std::vector<double> init_weights {1.001, 1.005, 1.01, 1.05, 1.1, 1.2, 1.25, 1.5, 1.75, 2.0, 2.5, 3.0, 4.0, 5.0};
                std::vector<size_t> required_counts {5, 10, 15, 30, 50};

                size_t amp_count_standadizer = demand_points.size() * (demand_points.size() - 1);

                std::chrono::system_clock::time_point start_time = std::chrono::system_clock::now();

                for (double init_weight : init_weights) {
                    for (size_t d_i {0}; d_i < required_counts.size(); d_i++) {
                        size_t damp_required_count = required_counts.at(d_i);
                        for (size_t a_i {d_i}; a_i < required_counts.size(); a_i++) {
                            size_t amp_required_count = required_counts.at(a_i);
                            for (size_t trial {0}; trial < trial_num; trial++) {
                                Weight_Passability_WTSN w_region_2 {init_weight, 
                                                                    amp_count_standadizer, 
                                                                    damp_required_count, 
                                                                    amp_required_count};
                                Region_2_WTSN region_2_wtsn {w_region_2};
                                std::vector<std::shared_ptr<Region_2_WTSN>> region_ptrs {std::make_shared<Region_2_WTSN>(region_2_wtsn)};
                                rdn_2_wtsn.weight_edges(region_ptrs);

                                // シミュレータの定義
                                std::shared_ptr<rDn_2_WTSN> rdn_2_wtsn_ptr = std::make_shared<rDn_2_WTSN>(rdn_2_wtsn);
                                Simulator_WTSN simulator (domain_2, 
                                                        rdn_2_wtsn_ptr, 
                                                        ifile_path);
                                
                                // セットアップ
                                simulator.setup(amp_count_standadizer, 
                                                1000);
                                
                                // 実行
                                size_t seed = seed_dist(Random_Engine::get_engine());
                                Random_Engine::set_seed(seed);
                                simulator.run();

                                // 記録                                
                                Net_2 simplified_network = simulator.simplify_wtsn();

                                if (!simulator.has_valid_result()) {
                                    output_file << std::scientific 
                                            << std::setprecision(std::numeric_limits<double>::max_digits10) 
                                            << seed << "," 
                                            << init_weight << "," 
                                            << damp_required_count << "," 
                                            << amp_required_count << ","
                                            << "" << "," 
                                            << "" << std::endl;
                                } else {
                                    // double total_detour = simulator.calc_total_detour(simplified_network, true);
                                    // double total_length = simulator.calc_total_length(simplified_network);

                                    std::pair <double, double> total_length_and_detour = simulator.evaluate_network(simplified_network, 
                                                                                                                       false, 
                                                                                                                       true, 
                                                                                                                       {}, 
                                                                                                                       true);
                                    double total_length = total_length_and_detour.first;
                                    double total_detour = total_length_and_detour.second;

                                    output_file << std::scientific 
                                            << std::setprecision(std::numeric_limits<double>::max_digits10) 
                                            << seed << "," 
                                            << init_weight << "," 
                                            << damp_required_count << "," 
                                            << amp_required_count << ","
                                            << total_length << "," 
                                            << total_detour << std::endl;
                                }
                            }                           
                        }
                    }
                }

                std::chrono::system_clock::time_point end_time = std::chrono::system_clock::now();
                std::chrono::duration<double> elapsed_seconds = end_time - start_time;

                output_file.close();
                std::cout << "Finished case " << case_num << " in " << elapsed_seconds.count() << " seconds)" << std::endl;

            }

            break;
            
        }
        case 12: {
            //** WTSNの性能評価実験 **//
            const std::string case_num_str = argv[2];
            const std::string seed_str = argv[3];
            const std::string init_weight_str = argv[4];
            const std::string damp_count_str = argv[5];
            const std::string amp_count_str = argv[6];

            const size_t case_num = std::stoul(case_num_str);
            const size_t seed = std::stoul(seed_str);
            const double init_weight = std::stod(init_weight_str);
            const size_t damp_required_count = std::stoul(damp_count_str);
            const size_t amp_required_count = std::stoul(amp_count_str);
            
            // ファイルの読み込み
            std::string ifile_path = "/home/workspace/data/experiment_wtsn/terminal5/beta2/config_" + std::to_string(case_num) + ".json";
            std::ifstream input_file(ifile_path);
            if (!input_file) {
                std::cerr << "Error opening file: " << ifile_path << std::endl;
                return EXIT_FAILURE;
            }
            nlohmann::json input_json;
            input_file >> input_json;
            input_file.close();

            std::string nwconfig_file_path = "/home/workspace/nwconfig_" + std::to_string(case_num) + ".txt";
            std::ofstream nwconfig_file(nwconfig_file_path, std::ios::app);
            std::string log_file_path = "/home/workspace/log_" + std::to_string(case_num) + ".txt";
            std::ofstream log_file(log_file_path, std::ios::app);

            // 需要点
            std::vector<Point_2> demand_points;
            for (const auto& point : input_json["node_coordinates"]) {
                demand_points.emplace_back(point[0], point[1]);
            }

            // 需要点のバウンディングボックス
            double xmin {std::numeric_limits<double>::max()};
            double xmax {std::numeric_limits<double>::lowest()};
            double ymin {std::numeric_limits<double>::max()};
            double ymax {std::numeric_limits<double>::lowest()};

            for (const auto& point : demand_points) {
                if (point.x() < xmin) xmin = point.x();
                if (point.x() > xmax) xmax = point.x();
                if (point.y() < ymin) ymin = point.y();
                if (point.y() > ymax) ymax = point.y();
            }

            Polygon_2 bbox;
            bbox.push_back(Point_2(xmin, ymin));
            bbox.push_back(Point_2(xmax, ymin));
            bbox.push_back(Point_2(xmax, ymax));
            bbox.push_back(Point_2(xmin, ymax));

            // domain
            double bbox_area = bbox.area();
            double offset_dist = std::sqrt(bbox_area) * 0.05;
            std::vector<boost::shared_ptr<Polygon_2>> offset_polygons = CGAL::create_exterior_skeleton_and_offset_polygons_2(offset_dist, bbox);
            Polygon_2 domain_2 = *(offset_polygons.at(0));

            // ランダムドロネー網
            rDn_2_WTSN rdn_2_wtsn(50000, domain_2);
            rdn_2_wtsn.initialize();

            // 障害物との交差判定
            std::vector<std::shared_ptr<Obstacle_2>> domain_2_ptrs = Obstacle_2::convert_polygon(domain_2, 
                                                                                                false, 
                                                                                                false, 
                                                                                                true, 
                                                                                                Obstacle_2::DOMAIN_NAME);
            rdn_2_wtsn.disconnect_edges(domain_2_ptrs);

            // 設定
            size_t amp_count_standadizer = demand_points.size() * (demand_points.size() - 1);

            std::chrono::system_clock::time_point start_time = std::chrono::system_clock::now();

            Weight_Passability_WTSN w_region_2 {init_weight, 
                                                amp_count_standadizer, 
                                                damp_required_count, 
                                                amp_required_count};
            Region_2_WTSN region_2_wtsn {w_region_2};
            std::vector<std::shared_ptr<Region_2_WTSN>> region_ptrs {std::make_shared<Region_2_WTSN>(region_2_wtsn)};
            rdn_2_wtsn.weight_edges(region_ptrs);

            // シミュレータの定義
            std::shared_ptr<rDn_2_WTSN> rdn_2_wtsn_ptr = std::make_shared<rDn_2_WTSN>(rdn_2_wtsn);
            Simulator_WTSN simulator (domain_2, 
                                    rdn_2_wtsn_ptr, 
                                    ifile_path);
            
            // セットアップ
            simulator.setup(amp_count_standadizer, 
                            1000);
            
            // 実行
            Random_Engine::set_seed(seed);
            simulator.run();

            // 記録                                
            Net_2 simplified_network = simulator.simplify_wtsn();  

            std::chrono::system_clock::time_point end_time = std::chrono::system_clock::now();
            std::chrono::duration<double> elapsed_seconds = end_time - start_time;
            std::cout << "Finished case " << case_num << " in " << elapsed_seconds.count() << " seconds)" << std::endl;

            Net_2::edge_iterator eit, eit_end;
            for (boost::tie(eit, eit_end) = boost::edges(simplified_network); eit != eit_end; ++eit) {
                auto src = boost::source(*eit, simplified_network);
                auto tgt = boost::target(*eit, simplified_network);
                auto src_p_ptr = simplified_network[src];
                auto tgt_p_ptr = simplified_network[tgt];
                nwconfig_file << "line" << std::endl;
                nwconfig_file << src_p_ptr->x() << "," << src_p_ptr->y() << ",0.0" << std::endl;
                nwconfig_file << tgt_p_ptr->x() << "," << tgt_p_ptr->y() << ",0.0" << std::endl;
            }

            nwconfig_file.close();

            simulator.save_log(log_file);
            log_file.close();
            
            if (simulator.has_valid_result()) {
                std::cout << "Evaluation" << std::endl;
                std::pair <double, double> total_length_and_detour = simulator.evaluate_network(simplified_network, 
                                                                                                    false, 
                                                                                                    true, 
                                                                                                    {}, 
                                                                                                    true);
                double total_length = total_length_and_detour.first;
                double total_detour = total_length_and_detour.second;

                std::cout << std::scientific 
                        << std::setprecision(std::numeric_limits<double>::max_digits10) 
                        << seed << "," 
                        << init_weight << "," 
                        << damp_required_count << "," 
                        << amp_required_count << ","
                        << total_length << "," 
                        << total_detour << std::endl;
            }

            break;
            
        }
        case 13: {
            // Michigan State Universityのシミュレーション
            std::chrono::system_clock::time_point start_time = std::chrono::system_clock::now();

            std::vector<std::string> args(argv, argv + argc);
            run_simulation_msu(args);

            std::chrono::system_clock::time_point end_time = std::chrono::system_clock::now();
            std::chrono::duration<double> elapsed_seconds = end_time - start_time;
            std::cout << "\nFinished in " << elapsed_seconds.count() << " seconds)" << std::endl;

            break;

        }
        case 14: {
            // Michigan State Universityのシミュレーション
            const std::string comb_num_str = argv[2];
            const size_t comb_num = std::stoul(comb_num_str);

            std::vector<double> init_weights {1.1, 1.2, 1.3, 1.4, 1.5};
            std::vector<size_t> seeds {17, 19, 23, 29, 31};

            std::vector<size_t> damp_required_counts {5, 10, 30};
            std::vector<size_t> amp_required_counts {5, 10, 30};
            std::vector<double> betas {0.5, 1.0, 1.5, 2.0};

            std::vector<std::pair<double, size_t>> combs_init_weight_seed {};
            for (const auto& init_weight : init_weights) {
                for (const auto& seed : seeds) {
                    combs_init_weight_seed.emplace_back(init_weight, seed);
                }
            }

            double init_weight;
            size_t seed;
            try {
                auto comb = combs_init_weight_seed.at(comb_num);
                init_weight = comb.first;
                seed = comb.second;
            } catch (const std::out_of_range& e) {
                std::cerr << "Combination number out of range: " << comb_num << std::endl;
                return EXIT_FAILURE;
            }
                
            for (const auto& damp_required_count : damp_required_counts) {
                for (const auto& amp_required_count : amp_required_counts) {
                    for (const auto& beta : betas) {
                        std::cout << "\n===== Running simulation with parameters =====\n"
                                  << "init_weight=" << init_weight << "\n"
                                  << "damp_required_count=" << damp_required_count << "\n"
                                  << "amp_required_count=" << amp_required_count << "\n"
                                  << "beta=" << beta << "\n"
                                  << "seed=" << seed << "\n"
                                  << "================================================" << std::endl;
                        std::chrono::system_clock::time_point start_time = std::chrono::system_clock::now();
                        run_simulation_msu(init_weight, 
                                            damp_required_count, 
                                            amp_required_count, 
                                            beta, 
                                            seed);
                        std::chrono::system_clock::time_point end_time = std::chrono::system_clock::now();
                        std::chrono::duration<double> elapsed_seconds = end_time - start_time;
                        std::cout << "\nFinished in " << elapsed_seconds.count() << " seconds)" << std::endl;
                    }
                }
            }

            break;

        }
        case 15: {
            //** AIJ2025図版作成用 **// 
            // 対象領域の設定
            std::vector<Point_2> domain_points;
            domain_points.emplace_back(0.0, 0.0);
            domain_points.emplace_back(0.0, 10000.0);
            domain_points.emplace_back(10000.0, 10000.0);
            domain_points.emplace_back(10000.0, 0.0);
            Polygon_2 domain_2(domain_points.begin(), domain_points.end());

            // 対象領域の周辺を障害物として登録
            std::vector<std::shared_ptr<Obstacle_2>> obstacle_2_ptrs = Obstacle_2::convert_polygon(
                                                                                            domain_2, 
                                                                                            false, 
                                                                                            false, 
                                                                                            true, 
                                                                                            Obstacle_2::DOMAIN_NAME);

            // ランダムドロネー網の初期化
            std::cout << "initializing" << std::endl;
            rDn_2 rdn_2(10000, domain_2);
            rdn_2.initialize();

            // 障害物との交差判定
            std::cout << "disconnecting" << std::endl;
            rdn_2.disconnect_edges(obstacle_2_ptrs);

            // 最短経路木の計算
            std::cout << "calculating shortest path tree" << std::endl;
            Point_2 p_2 (1000.0, 1000.0);
            Net_2::vertex_descriptor vantage_node_2 = rdn_2.find_nearest_node(p_2);
        
            std::vector<std::pair<Net_2::vertex_descriptor, double>> spt_r_2 = rdn_2.calculate_shortest_path_tree(vantage_node_2, Net_2::MODE_ROUTE, true, true);
            
            // 最短路の計算
            std::cout << "calculating shortest path" << std::endl;
            Point_2 q_2 (9000.0, 9000.0);

            Net_2::vertex_descriptor target_node_2 = rdn_2.find_nearest_node(q_2);
            std::deque<std::pair<Net_2::vertex_descriptor, double>> shortest_path = rdn_2.calculate_shortest_path(vantage_node_2, target_node_2, Net_2::MODE_ROUTE, true, true);

            // 書き出し
            std::string node_2_f_path {"/home/workspace/data/AIJ2025/nodes_2.cout"};
            std::string edge_2_f_path {"/home/workspace/data/AIJ2025/edges_2.cout"};
            std::string adjacency_2_f_path {"/home/workspace/data/AIJ2025/adjacency_2.cout"};

            rdn_2.write_nodes(node_2_f_path);
            rdn_2.write_edges(edge_2_f_path);
            rdn_2.write_adjacency(adjacency_2_f_path, Net_2::MODE_ROUTE);

            std::ofstream g_2("/home/workspace/data/AIJ2025/spt_route_2.cout");
            for (size_t i {0}; i < spt_r_2.size(); ++i) {
                g_2 << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << i << " " << spt_r_2.at(i).first << " " << spt_r_2.at(i).second << std::endl;
            }

            std::ofstream h_2("/home/workspace/data/AIJ2025/shortest_path_route_2.cout");
            for (const auto& [vertex, cost] : shortest_path) {
                h_2 << vertex << " ";
            }

        }
        case 16: {
            //** Komaba II campus AED Location Planning **//
            typedef std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> Facilities_Signs_Pair;

            //* データフォルダの入力
            std::string data_folder_path;
            std::cout << "Enter the data folder path: ";
            std::cin >> data_folder_path;

            //* 入力情報の読み込み
            Polygon_2 domain;                                           // 対象領域
            std::vector<std::shared_ptr<Obstacle_2>> buildings;         // 建物（通過不可、不可視）
            std::vector<std::shared_ptr<Obstacle_2>> barriers;          // 障壁（通過不可、可視）
            std::vector<std::shared_ptr<Obstacle_2>> domain_segments;   // 対象領域の外形線
            std::vector<Point_2> base_points;                           // ベースポイント
            Point_2 inner_point;                                        // 対象領域内部にある点
            std::vector<Point_2> default_AED_points;                    // 現状のAEDの座標

            std::string input_data_folder = data_folder_path + "/input/";
            std::string domain_f_path = input_data_folder + "domain.cin";
            std::string buildings_f_path = input_data_folder + "buildings.cin";
            std::string barriers_f_path = input_data_folder + "barriers.cin";
            std::string basepoints_f_path = input_data_folder + "basepoints.cin";
            std::string inner_point_f_path = input_data_folder + "inner_point.cin";
            std::string default_AED_points_f_path = input_data_folder + "default_AED_points.cin";

            // 対象領域
            domain = Net_2::read_domain(domain_f_path);
            
            // 障害物
            buildings = Obstacle_2::read_obstacles(buildings_f_path);
            barriers = Obstacle_2::read_obstacles(barriers_f_path);
            domain_segments = Obstacle_2::convert_polygon(domain, 
                                            false, 
                                            false, 
                                            true, 
                                            Obstacle_2::DOMAIN_NAME);

            std::vector<std::shared_ptr<Obstacle_2>> obstacles;
            obstacles.insert(obstacles.end(), buildings.begin(), buildings.end());
            obstacles.insert(obstacles.end(), barriers.begin(), barriers.end());
            obstacles.insert(obstacles.end(), domain_segments.begin(), domain_segments.end());

            // ベースポイント
            std::ifstream basepoints_file(basepoints_f_path);

            if (!basepoints_file.is_open()) {
                std::cerr << "Could not open the basepoints file!" << std::endl;
            }

            std::string bline;
            double bx;
            double by;
            while (std::getline(basepoints_file, bline)) {
                std::istringstream bline_stream(bline);
                bline_stream >> bx >> by;
                base_points.emplace_back(bx, by);
            }
            basepoints_file.close();

            // 内部点
            std::ifstream inner_point_file(inner_point_f_path);
            double x, y;
            inner_point_file >> x >> y;
            inner_point = Point_2(x, y);
            inner_point_file.close();

            // 現状のAEDの座標
            std::ifstream default_AED_points_file(default_AED_points_f_path);

            if (!default_AED_points_file.is_open()) {
                std::cerr << "Could not open the default AED points file!" << std::endl;
            } 

            std::string aline;
            double ax;
            double ay;
            while (std::getline(default_AED_points_file, aline)) {
                std::istringstream aline_stream(aline);
                aline_stream >> ax >> ay;
                default_AED_points.emplace_back(ax, ay);
            }
            default_AED_points_file.close();

            //* 焼きなまし法のハイパーパラメータの設定
            double init_temperature = 1000.0;     // 初期温度
            double cooling_rate = 0.999;          // 冷却率
            double max_iter = 1000;               // 最大反復回数

            //* 試行するパラメータセット
            size_t optim_mode = FSLP_SA::MODE_MINSUM;
            size_t rDn_size = 10000;
            std::vector<size_t> seeds {
                17,//19,23,29, 31, 37, 41, 43, 47, 53, 59, 61, 67, 71, 73,  // 小規模用
                79//,83,89,97,101,103,107,109,113,127,131,137,139,149,151   // 大規模用
            };
            size_t trial_num = 2; // 内1回は現状のAED配置での評価
            std::vector<size_t> AED_nums_small = {3, 4, 5, 6};  // 小規模用のAEDの数
            std::vector<size_t> AED_nums_large = {10, 9, 8, 7}; // 大規模用のAEDの数
            std::vector<double> visible_ranges = {50000.0, 0.0, 10000.0, 20000.0, 30000.0, 40000.0};

            //* 進行状況出力
            size_t total_tasks =
                seeds.size() / 2 * // 小規模と大規模でシードを分ける
                (AED_nums_small.size() + AED_nums_large.size()) *
                visible_ranges.size() *
                trial_num;

            std::size_t finished_tasks = 0;
            auto global_start = std::chrono::steady_clock::now();

            //* 実行
            #pragma omp parallel for schedule(dynamic) // シードごとに並列化
            for (size_t s_i = 0; s_i < seeds.size(); s_i++) {

                size_t seed = seeds[s_i];

                // AEDの数の設定（シードのインデックスに応じて小規模と大規模を切り替え）
                const std::vector<size_t>& AED_nums =
                    (s_i < seeds.size()/2) ? AED_nums_small : AED_nums_large;

                #pragma omp critical
                std::cout << "seed " << seed
                        << " thread " << omp_get_thread_num()
                        << std::endl;

                Random_Engine::set_seed(seed);
                auto& rng = Random_Engine::get_engine();

                //* 出力の設定
                bool show_progress = false;
                bool logging = true;
                size_t solution_id {seed * 1000000};

                std::string log_data_folder = data_folder_path + "/log/";
                std::string output_data_folder = data_folder_path + "/output/";

                std::string seed_tag = "seed_" + std::to_string(seed);
                std::ofstream parameter_table(output_data_folder + "parameters_" + seed_tag + ".csv");
                std::ofstream result_table(output_data_folder + "experiment_results_" + seed_tag + ".csv");
                std::ofstream solution_table(output_data_folder + "solutions_" + seed_tag + ".csv");
                
                if (!parameter_table.is_open()) {
                    std::cerr << "Failed to open parameter_table\n";
                }
                if (!result_table.is_open()) {
                    std::cerr << "Failed to open result_table\n";
                }
                if (!solution_table.is_open()) {
                    std::cerr << "Failed to open solution_table\n";
                }
                
                parameter_table << std::scientific
                            << std::setprecision(std::numeric_limits<double>::max_digits10);
                result_table << std::scientific
                            << std::setprecision(std::numeric_limits<double>::max_digits10);
                solution_table << std::scientific
                            << std::setprecision(std::numeric_limits<double>::max_digits10);

                parameter_table
                    << "init_temperature,"
                    << "cooling_rate,"
                    << "max_iter,"
                    << "mode,"
                    << "rDn_size,"
                    << "solution_id,"
                    << "seed,"
                    << "trial,"
                    << "#facility,"
                    << "vis_range_facility,"
                    << "#sign,"
                    << "vis_range_sign,"
                    << std::endl;

                result_table
                    << "solution_id,"
                    << "seed,"
                    << "trial,"
                    << "cost,"
                    << "runtime"
                    << std::endl;

                solution_table
                    << "solution_id,"
                    << "seed,"
                    << "trial,"
                    << "type,"
                    << "node_id,"
                    << "x,"
                    << "y,"
                    << "z"
                    << std::endl;

                // solution table の書き出し関数
                // auto write_nodes = [&](const std::shared_ptr<FSLP_SA> solver_ptr, 
                //                     const size_t seed, 
                //                     const int trial, 
                //                     const std::string& type, 
                //                     const auto& container) {

                //     for (const auto& id : container) {

                //         Node_2 node = *((*(solver_ptr->net_fslp.net_ptr))[id]);

                //         solution_table
                //             << solution_id << ","
                //             << seed << ","
                //             << trial << ","
                //             << type << ","
                //             << id << ","
                //             << node.x() << ","
                //             << node.y() << ","
                //             << "0.0"
                //             << std::endl;
                //     }
                // };

                auto write_nodes = [](
                    std::ofstream& solution_table,
                    const std::shared_ptr<FSLP_SA> solver_ptr, 
                    const size_t solution_id,
                                    const size_t seed, 
                                    const int trial, 
                                    const std::string& type, 
                    const auto& container) 
                {
                    for (const auto& id : container) {

                        Node_2 node = *((*(solver_ptr->net_fslp.net_ptr))[id]);

                        solution_table
                            << solution_id << ","
                            << seed << ","
                            << trial << ","
                            << type << ","
                            << id << ","
                            << node.x() << ","
                            << node.y() << ","
                            << "0.0"
                            << std::endl;
                    }
                };

                // distribution table の書き出し関数
                auto write_distribution = [&](
                    std::ofstream& distribution_table,
                    const std::shared_ptr<FSLP_SA> solver_ptr, 
                    const size_t seed, 
                    const int trial) 
                {
                    distribution_table
                        << "solution_id,"
                        << "seed,"
                        << "trial,"
                        << "node_id,"
                        << "x,"
                        << "y,"
                        << "z,"
                        << "accessibility"
                        << "pattern"
                        << std::endl;

                    for (const auto& demand : solver_ptr->net_fslp.get_demands()) {
                        std::pair<size_t, double> accessibility = solver_ptr->net_fslp.calculate_cost(demand);

                        distribution_table
                            << solution_id << ","
                            << seed << ","
                            << trial << ","
                            << demand << ","
                            << (*solver_ptr->net_fslp.net_ptr)[demand]->x() << ","
                            << (*solver_ptr->net_fslp.net_ptr)[demand]->y() << ","
                            << "0.0" << ","
                            << accessibility.second << ","
                            << accessibility.first
                            << '\n';
                    }
                };

                // ランダムドロネー網の設定
                rDn_2 rdn(rDn_size, domain);
                rdn.initialize(rng);
                rdn.disconnect_edges(obstacles);
                std::shared_ptr<Net_2> rdn_ptr = std::make_shared<rDn_2>(rdn);

                // 平均エッジ長の計算
                double total_edge_length = 0.0;
                Net_2::edge_iterator eit, eit_end;
                for (boost::tie(eit, eit_end) = boost::edges(*rdn_ptr); eit != eit_end; ++eit) {
                    auto src = boost::source(*eit, *rdn_ptr);
                    auto tgt = boost::target(*eit, *rdn_ptr);
                    auto src_p = (*rdn_ptr)[src];
                    auto tgt_p = (*rdn_ptr)[tgt];
                    double edge_length = std::sqrt(
                        std::pow(src_p->x() - tgt_p->x(), 2) + 
                        std::pow(src_p->y() - tgt_p->y(), 2)
                    );
                    total_edge_length += edge_length;
                }
                double num_edges = boost::num_edges(*rdn_ptr);
                double avg_edge_length = (num_edges > 0) ? total_edge_length / num_edges : 0.0;

                // 現状を評価
                solution_id++;

                // 実行済みならスキップ
                std::string current_result_file = output_data_folder + 
                                                "distribution_" + 
                                                std::to_string(seed) + 
                                                "_" +
                                                std::to_string(default_AED_points.size()) + 
                                                "_" +
                                                std::to_string(0.0) +
                                                "_" +
                                                std::to_string(-1) + 
                                                ".csv";
                
                if (std::filesystem::exists(current_result_file)) {
                    #pragma omp critical
                    std::cout << "Skipping current state evaluation for seed " << seed 
                              << " (already exists: " << current_result_file << ")" << std::endl;
                } else {
                    Net_FSLP tmp_net_fslp(rdn_ptr);
                    tmp_net_fslp.set_visible_length(0.0); // 建物内にあるため見えない
                    tmp_net_fslp.set_demands(inner_point);
                    tmp_net_fslp.initialize_facilities(default_AED_points);
                    tmp_net_fslp.initialize_signs(0);
                    tmp_net_fslp.initialize_anchors(base_points);

                    std::cout << "seed " 
                            << seed
                            << " rDn initialized with " 
                            << boost::num_vertices(*rdn_ptr) 
                            << " nodes (demand node: " 
                            << tmp_net_fslp.get_demands().size() 
                            << ") and " 
                            << boost::num_edges(*rdn_ptr) 
                            << " edges (average edge length: " 
                            << avg_edge_length
                            << ")"
                            << std::endl;

                    std::shared_ptr<FSLP_SA> tmp_solver_ptr = std::make_shared<FSLP_SA>(tmp_net_fslp);
                    Facilities_Signs_Pair default_solution = std::make_pair(tmp_net_fslp.get_facilities(), tmp_net_fslp.get_signs());
                    double tmp_cost = tmp_solver_ptr->evaluate_function(default_solution, optim_mode);

                    parameter_table
                        << init_temperature << ","
                        << cooling_rate << ","
                        << max_iter << ","
                        << optim_mode << ","
                        << rDn_size << ","
                        << solution_id << ","
                        << seed << ","
                        << -1 << ","
                        << default_AED_points.size() << ","
                        << 0.0 << ","
                        << 0 << ","
                        << 0.0 << ","
                            << std::endl;
                    parameter_table.flush();

                    result_table
                        << solution_id << ","
                        << seed << ","
                        << -1 << ","
                        << tmp_cost << ","
                        << ""
                        << std::endl;
                    result_table.flush();

                    write_nodes(solution_table, tmp_solver_ptr, solution_id, seed, -1, "facility", default_solution.first);
                    write_nodes(solution_table, tmp_solver_ptr, solution_id, seed, -1, "sign", default_solution.second);
                    write_nodes(solution_table, tmp_solver_ptr, solution_id, seed, -1, "anchor", tmp_solver_ptr->net_fslp.get_anchors());

                    std::ofstream tmp_distribution_table(output_data_folder + 
                                                    "distribution_" + 
                                                    std::to_string(seed) + 
                                                    "_" +
                                                    std::to_string(default_AED_points.size()) + 
                                                    "_" +
                                                    std::to_string(0.0) +
                                                    "_" +
                                                    std::to_string(-1) + 
                                                    ".csv");
                    write_distribution(tmp_distribution_table,tmp_solver_ptr, seed, -1);

                    // 設定をもとに戻す
                    tmp_net_fslp.clear();

                    }

                // パラメータセットごとに最適化
                for (const auto& AED_num : AED_nums) {
                    for (const auto& visible_range : visible_ranges) {
                        for (size_t trial {0}; trial < trial_num; trial++) {
                            solution_id++;
                            
                            // 実行済みならスキップ
                            std::string current_distribution_file = output_data_folder + 
                                                            "distribution_" + 
                                                            std::to_string(seed) + 
                                                            "_" +
                                                            std::to_string(AED_num) + 
                                                            "_" +
                                                            std::to_string(visible_range) +
                                                            "_" +
                                                            std::to_string(trial) + 
                                                            ".csv";
                            
                            if (std::filesystem::exists(current_distribution_file)) {
                                #pragma omp critical
                                std::cout << "Skipping AED_num=" << AED_num 
                                          << ", visible_range=" << visible_range 
                                          << ", trial=" << trial 
                                          << " for seed " << seed 
                                          << " (already exists: " << current_distribution_file << ")" << std::endl;
                                continue;
                            }
                            
                            // ソルバの設定                      
                            Net_FSLP net_fslp(rdn_ptr);
                            net_fslp.set_visible_length(visible_range);
                            net_fslp.set_demands(inner_point);
                            net_fslp.initialize_facilities(AED_num);
                            net_fslp.initialize_signs(0);
                            net_fslp.initialize_anchors(base_points);

                            // 最初の試行は現状のAED配置を含める
                            if (AED_num >= default_AED_points.size() && trial == 0) {
                                std::vector<Net_2::vertex_descriptor> initial_facility_nodes;
                                for (const auto& default_AED_point : default_AED_points) {
                                    Net_2::vertex_descriptor nearest_node = net_fslp.search_nearest_demand(default_AED_point);
                                    initial_facility_nodes.push_back(nearest_node);
                                }
                                
                                size_t additional_AED_num = AED_num - default_AED_points.size();
                                std::vector<Net_2::vertex_descriptor> additional_facility_nodes = random_sampling(net_fslp.get_demands(), additional_AED_num, false);
                                
                                initial_facility_nodes.insert(initial_facility_nodes.end(), additional_facility_nodes.begin(), additional_facility_nodes.end());
                                net_fslp.set_facilities(initial_facility_nodes);
                            }

                            Facilities_Signs_Pair initial_solution = std::make_pair(net_fslp.get_facilities(), net_fslp.get_signs());

                            std::shared_ptr<FSLP_SA> solver_ptr = std::make_shared<FSLP_SA>(net_fslp);

                            Simulated_Annealing<std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>> sa(
                                init_temperature,    
                                cooling_rate,      
                                max_iter,       
                                [solver_ptr, optim_mode](const std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> solution){
                                    return solver_ptr->evaluate_function(solution, optim_mode);
                                }, 
                                [solver_ptr](const std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>& current_solution){
                                    return solver_ptr->generate_neighbor_function_with_jump(current_solution);
                                }
                            );

                            // 求解
                            std::string log_file_name = log_data_folder + "log_fslp_" + std::to_string(solution_id) + ".cout";
                            std::ofstream log_file(log_file_name);

                            auto start = std::chrono::high_resolution_clock::now();
                            Facilities_Signs_Pair best_solution = sa.solve(initial_solution, show_progress, logging, &log_file);
                            auto end = std::chrono::high_resolution_clock::now();

                            // 結果の記録
                            double cost = solver_ptr->evaluate_function(best_solution, optim_mode);
                            auto runtime = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();

                            parameter_table
                                << init_temperature << ","
                                << cooling_rate << ","
                                << max_iter << ","
                                << optim_mode << ","
                                << rDn_size << ","
                                << solution_id << ","
                                << seed << ","
                                << trial << ","
                                << AED_num << ","
                                << visible_range << ","
                                << 0 << ","
                                << visible_range << ","
                                << std::endl;
                            parameter_table.flush();

                            result_table
                                << solution_id << ","
                                << seed << ","
                                << trial << ","
                                << cost << ","
                                << runtime
                                << std::endl;
                            result_table.flush();

                            write_nodes(solution_table, solver_ptr, solution_id, seed, trial, "facility", best_solution.first);
                            write_nodes(solution_table, solver_ptr, solution_id, seed, trial, "sign", best_solution.second);
                            write_nodes(solution_table, solver_ptr, solution_id, seed, trial, "anchor", solver_ptr->net_fslp.get_anchors());

                            std::ofstream distribution_table(output_data_folder + 
                                                            "distribution_" + 
                                                            std::to_string(seed) + 
                                                            "_" +
                                                            std::to_string(AED_num) + 
                                                            "_" +
                                                            std::to_string(visible_range) +
                                                            "_" +
                                                            std::to_string(trial) + 
                                                            ".csv");
                            write_distribution(distribution_table, solver_ptr, seed, trial);

                            // 設定をもとに戻す
                            net_fslp.clear();

                            // 進行状況
                            size_t done;

                            #pragma omp atomic capture
                            done = ++finished_tasks;

                            auto now = std::chrono::steady_clock::now();
                            double elapsed =
                                std::chrono::duration<double>(now - global_start).count();

                            double rate = done / elapsed;
                            double remaining = (total_tasks - done) / rate;
                            
                            #pragma omp critical
                            {
                            std::cout << "\rProgress "
                                    << done << "/" << total_tasks
                                    << " | ETA "
                                    << remaining/60 << " min"
                                    << std::flush;
                            }

                        }
                    }
                }

            }

            break;
        }
        case 17: {
            //** 到達可能点の確認 **//   

            typedef std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> Facilities_Signs_Pair;

            //* データフォルダの入力
            std::string data_folder_path;
            std::cout << "Enter the data folder path: ";
            std::cin >> data_folder_path;

            //* 入力情報の読み込み
            Polygon_2 domain;                                           // 対象領域
            std::vector<std::shared_ptr<Obstacle_2>> buildings;         // 建物（通過不可、不可視）
            std::vector<std::shared_ptr<Obstacle_2>> barriers;          // 障壁（通過不可、可視）
            std::vector<std::shared_ptr<Obstacle_2>> domain_segments;   // 対象領域の外形線
            std::vector<Point_2> base_points;                           // ベースポイント
            Point_2 inner_point;                                        // 対象領域内部にある点
            std::vector<Point_2> default_AED_points;                    // 現状のAEDの座標

            std::string input_data_folder = data_folder_path + "/input/";
            std::string domain_f_path = input_data_folder + "domain.cin";
            std::string buildings_f_path = input_data_folder + "buildings.cin";
            std::string barriers_f_path = input_data_folder + "barriers.cin";
            std::string basepoints_f_path = input_data_folder + "basepoints.cin";
            std::string inner_point_f_path = input_data_folder + "inner_point.cin";
            std::string default_AED_points_f_path = input_data_folder + "default_AED_points.cin";

            // 対象領域
            domain = Net_2::read_domain(domain_f_path);
            
            // 障害物
            buildings = Obstacle_2::read_obstacles(buildings_f_path);
            barriers = Obstacle_2::read_obstacles(barriers_f_path);
            domain_segments = Obstacle_2::convert_polygon(domain, 
                                            false, 
                                            false, 
                                            true, 
                                            Obstacle_2::DOMAIN_NAME);

            std::vector<std::shared_ptr<Obstacle_2>> obstacles;
            obstacles.insert(obstacles.end(), buildings.begin(), buildings.end());
            obstacles.insert(obstacles.end(), barriers.begin(), barriers.end());
            obstacles.insert(obstacles.end(), domain_segments.begin(), domain_segments.end());

            // ベースポイント
            std::ifstream basepoints_file(basepoints_f_path);

            if (!basepoints_file.is_open()) {
                std::cerr << "Could not open the basepoints file!" << std::endl;
            }

            std::string bline;
            double bx;
            double by;
            while (std::getline(basepoints_file, bline)) {
                std::istringstream bline_stream(bline);
                bline_stream >> bx >> by;
                base_points.emplace_back(bx, by);
            }
            basepoints_file.close();
            
            // 内部点
            std::ifstream inner_point_file(inner_point_f_path);
            double x, y;
            inner_point_file >> x >> y;
            inner_point = Point_2(x, y);
            inner_point_file.close();

            // 現状のAEDの座標
            std::ifstream default_AED_points_file(default_AED_points_f_path);

            if (!default_AED_points_file.is_open()) {
                std::cerr << "Could not open the default AED points file!" << std::endl;
            } 

            std::string aline;
            double ax;
            double ay;
            while (std::getline(default_AED_points_file, aline)) {
                std::istringstream aline_stream(aline);
                aline_stream >> ax >> ay;
                default_AED_points.emplace_back(ax, ay);
            }
            default_AED_points_file.close();

        
            // ランダムドロネー網の初期化
            std::cout << "initializing" << std::endl;
            rDn_2 rdn(10000, domain);
            rdn.initialize();
            rdn.disconnect_edges(obstacles);

            std::shared_ptr<Net_2> rdn_ptr = std::make_shared<rDn_2>(rdn);
            Net_FSLP net_fslp(rdn_ptr);
            net_fslp.set_visible_length(100000.0); 
            net_fslp.set_demands(inner_point);
            net_fslp.initialize_facilities(default_AED_points);
            net_fslp.initialize_signs(0);
            net_fslp.initialize_anchors(base_points);
            
            // net_fslp.build_trees();
            // net_fslp.build_assignments();
            
            size_t optim_mode = FSLP_SA::MODE_MINSUM;
            std::shared_ptr<FSLP_SA> solver_ptr = std::make_shared<FSLP_SA>(net_fslp);
            Facilities_Signs_Pair default_solution = std::make_pair(net_fslp.get_facilities(), net_fslp.get_signs());
            double cost = solver_ptr->evaluate_function(default_solution, optim_mode);

            // 保存先の設定
            std::string node_f_path {"/home/workspace/data/simulation_UTKomaba2/nodes.cout"};
            std::string edge_f_path {"/home/workspace/data/simulation_UTKomaba2/edges.cout"};
            std::string adjacency_f_path {"/home/workspace/data/simulation_UTKomaba2/adjacency.cout"};
            std::ofstream spt_f_path("/home/workspace/data/simulation_UTKomaba2/spt.cout");
            std::ofstream reachable_nodes_f_path("/home/workspace/data/simulation_UTKomaba2/reachable_nodes.cout");
            std::ofstream visible_nodes_f_path("/home/workspace/data/simulation_UTKomaba2/visible_nodes.cout");
            std::ofstream demands_f_path("/home/workspace/data/simulation_UTKomaba2/demands.cout");
            std::ofstream facility_assignment_to_demand_f_path("/home/workspace/data/simulation_UTKomaba2/facility_assignment_to_demand.cout");
            std::ofstream sign_assignment_to_demand_f_path("/home/workspace/data/simulation_UTKomaba2/sign_assignment_to_demand.cout");
            std::ofstream facility_assignment_to_sign_f_path("/home/workspace/data/simulation_UTKomaba2/facility_assignment_to_sign.cout");
            std::ofstream facility_assignment_to_anchor_f_path("/home/workspace/data/simulation_UTKomaba2/facility_assignment_to_anchor.cout");
            std::ofstream anchor_assignment_to_demand_f_path("/home/workspace/data/simulation_UTKomaba2/anchor_assignment_to_demand.cout");

            // ネットワークの書き出し
            rdn.write_nodes(node_f_path);
            rdn.write_edges(edge_f_path);
            rdn.write_adjacency(adjacency_f_path, Net_2::MODE_ROUTE);
            
            // 最短経路木の計算
            Net_2::vertex_descriptor inner_node = rdn.find_nearest_node(inner_point);
            std::vector<std::pair<Net_2::vertex_descriptor, double>> spt = rdn.calculate_shortest_path_tree(inner_node, Net_2::MODE_ROUTE, true, true);
            
            
            for (size_t i {0}; i < spt.size(); ++i) {
                spt_f_path << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << i << " " << spt.at(i).first << " " << spt.at(i).second << std::endl;
            }
        
            // 到達可能なノードの書き出し
            std::cout << "calculating reachability" << std::endl;
            std::unordered_set<Net_2::vertex_descriptor> reachable_vertices = rdn.calculate_reachable_vertices(inner_point);
        
            for (const auto& v : reachable_vertices) {
                reachable_nodes_f_path << rdn[v]->x() << "," << rdn[v]->y() << ",0.0" << std::endl;
            }

            // 可視なノードの書き出し
            std::cout << "calculating visibility" << std::endl;
            std::unordered_set<Net_2::vertex_descriptor> visible_vertices = rdn.calculate_visible_vertices(inner_point);
        
            for (const auto& v : visible_vertices) {
                visible_nodes_f_path << rdn[v]->x() << "," << rdn[v]->y() << ",0.0" << std::endl;
            }

            // 需要点
            // for (const auto& demand : net_fslp.get_demands()) {
            //     demands_f_path << (*(net_fslp.net_ptr))[demand]->x() << "," << (*(net_fslp.net_ptr))[demand]->y() << ",0.0" << std::endl;
            // }
            for (const auto& demand : net_fslp.get_demands()) {
                demands_f_path << (*(solver_ptr->net_fslp.net_ptr))[demand]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[demand]->y() << ",0.0" << std::endl;
            }
            
            // 需要点の施設割当
            // std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> facility_assignment_to_demand = net_fslp.get_facility_assignment_to_demand();
            // for (const auto& [demand, facility] : facility_assignment_to_demand) {
            //     if (demand == facility) continue;

            //     facility_assignment_to_demand_f_path << std::scientific 
            //     << std::setprecision(std::numeric_limits<double>::max_digits10) 
            //     << "line "
            //     << (*(net_fslp.net_ptr))[demand]->x() << "," << (*(net_fslp.net_ptr))[demand]->y() << ",0.0" << " "
            //     << (*(net_fslp.net_ptr))[facility]->x() << "," << (*(net_fslp.net_ptr))[facility]->y() << ",0.0" << " " << std::endl;
            // }
            std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> facility_assignment_to_demand = solver_ptr->net_fslp.get_facility_assignment_to_demand();
            for (const auto& [demand, facility] : facility_assignment_to_demand) {
                if (demand == facility) continue;

                facility_assignment_to_demand_f_path << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << "line "
                << (*(solver_ptr->net_fslp.net_ptr))[demand]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[demand]->y() << ",0.0" << " "
                << (*(solver_ptr->net_fslp.net_ptr))[facility]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[facility]->y() << ",0.0" << " " << std::endl;
            }

            // 需要点のサイン割当
            // std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> sign_assignment_to_demand = net_fslp.get_sign_assignment_to_demand();
            // for (const auto& [demand, sign] : sign_assignment_to_demand) {
            //     if (demand == sign) continue;

            //     sign_assignment_to_demand_f_path << std::scientific 
            //     << std::setprecision(std::numeric_limits<double>::max_digits10) 
            //     << "line "
            //     << (*(net_fslp.net_ptr))[demand]->x() << "," << (*(net_fslp.net_ptr))[demand]->y() << ",0.0" << " "
            //     << (*(net_fslp.net_ptr))[sign]->x() << "," << (*(net_fslp.net_ptr))[sign]->y() << ",0.0" << " " << std::endl;
            // }
            std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> sign_assignment_to_demand = solver_ptr->net_fslp.get_sign_assignment_to_demand();
            for (const auto& [demand, sign] : sign_assignment_to_demand) {
                if (demand == sign) continue;

                sign_assignment_to_demand_f_path << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << "line "
                << (*(solver_ptr->net_fslp.net_ptr))[demand]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[demand]->y() << ",0.0" << " "
                << (*(solver_ptr->net_fslp.net_ptr))[sign]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[sign]->y() << ",0.0" << " " << std::endl;
            }

            // 施設のサイン割当
            // std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> facility_assignment_to_sign = net_fslp.get_facility_assignment_to_sign();
            // for (const auto& [facility, sign] : facility_assignment_to_sign) {
            //     if (facility == sign) continue;

            //     facility_assignment_to_sign_f_path << std::scientific 
            //     << std::setprecision(std::numeric_limits<double>::max_digits10) 
            //     << "line "
            //     << (*(net_fslp.net_ptr))[facility]->x() << "," << (*(net_fslp.net_ptr))[facility]->y() << ",0.0" << " "
            //     << (*(net_fslp.net_ptr))[sign]->x() << "," << (*(net_fslp.net_ptr))[sign]->y() << ",0.0" << " " << std::endl;
            // }
            std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> facility_assignment_to_sign = solver_ptr->net_fslp.get_facility_assignment_to_sign();
            for (const auto& [facility, sign] : facility_assignment_to_sign) {
                if (facility == sign) continue;

                facility_assignment_to_sign_f_path << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << "line "
                << (*(solver_ptr->net_fslp.net_ptr))[facility]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[facility]->y() << ",0.0" << " "
                << (*(solver_ptr->net_fslp.net_ptr))[sign]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[sign]->y() << ",0.0" << " " << std::endl;
            }

            // 施設の基点割当
            // std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> facility_assignment_to_anchor = net_fslp.get_facility_assignment_to_anchor();
            // for (const auto& [facility, anchor] : facility_assignment_to_anchor) {
            //     if (facility == anchor) continue;
                
            //     facility_assignment_to_anchor_f_path << std::scientific 
            //     << std::setprecision(std::numeric_limits<double>::max_digits10) 
            //     << "line "
            //     << (*(net_fslp.net_ptr))[facility]->x() << "," << (*(net_fslp.net_ptr))[facility]->y() << ",0.0" << " "
            //     << (*(net_fslp.net_ptr))[anchor]->x() << "," << (*(net_fslp.net_ptr))[anchor]->y() << ",0.0" << " " << std::endl;
            // }
            std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> facility_assignment_to_anchor = solver_ptr->net_fslp.get_facility_assignment_to_anchor();
            for (const auto& [facility, anchor] : facility_assignment_to_anchor) {
                if (facility == anchor) continue;
                
                facility_assignment_to_anchor_f_path << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << "line "
                << (*(solver_ptr->net_fslp.net_ptr))[facility]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[facility]->y() << ",0.0" << " "
                << (*(solver_ptr->net_fslp.net_ptr))[anchor]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[anchor]->y() << ",0.0" << " " << std::endl;
            }

            // 需要点の基点割当
            // std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> anchor_assignment_to_demand = net_fslp.get_anchor_assignment_to_demand();
            // for (const auto& [anchor, demand] : anchor_assignment_to_demand) {
            //     if (anchor == demand) continue;

            //     anchor_assignment_to_demand_f_path << std::scientific 
            //     << std::setprecision(std::numeric_limits<double>::max_digits10) 
            //     << "line "
            //     << (*(net_fslp.net_ptr))[anchor]->x() << "," << (*(net_fslp.net_ptr))[anchor]->y() << ",0.0" << " "
            //     << (*(net_fslp.net_ptr))[demand]->x() << "," << (*(net_fslp.net_ptr))[demand]->y() << ",0.0" << " " << std::endl;
            // }
            std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> anchor_assignment_to_demand = solver_ptr->net_fslp.get_anchor_assignment_to_demand();
            for (const auto& [anchor, demand] : anchor_assignment_to_demand) {
                if (anchor == demand) continue;

                anchor_assignment_to_demand_f_path << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << "line "
                << (*(solver_ptr->net_fslp.net_ptr))[anchor]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[anchor]->y() << ",0.0" << " "
                << (*(solver_ptr->net_fslp.net_ptr))[demand]->x() << "," << (*(solver_ptr->net_fslp.net_ptr))[demand]->y() << ",0.0" << " " << std::endl;
            }

            // 施設の被覆木の書き出し
            // std::unordered_map<Net_2::vertex_descriptor, 
            //                    std::vector<std::pair<Net_2::vertex_descriptor, double>>
            // > facility_coverage_trees = net_fslp.get_facility_coverage_trees();
            // for (const auto& [facility, coverage_tree] : facility_coverage_trees) {
            //     std::ofstream f("/home/workspace/data/simulation_UTKomaba2/facility_coverage_tree_" + std::to_string(facility) + ".cout");
            //     for (size_t i {0}; i < coverage_tree.size(); ++i) {
            //         f << std::scientific 
            //         << std::setprecision(std::numeric_limits<double>::max_digits10) 
            //         << "line "
            //         << (*(net_fslp.net_ptr))[facility]->x() << "," << (*(net_fslp.net_ptr))[facility]->y() << ",0.0" << " "
            //         << (*(net_fslp.net_ptr))[coverage_tree.at(i).first]->x() << "," << (*(net_fslp.net_ptr))[coverage_tree.at(i).first]->y() << ",0.0" << " " << std::endl;
            //     }
            //     f.close();
            // }

            // 施設の最短経路木の書き出し
            // std::vector<std::pair<Net_2::vertex_descriptor, double>> facility_shortest_path_tree = net_fslp.get_facility_shortest_path_tree();
            // std::ofstream g("/home/workspace/data/simulation_UTKomaba2/facility_shortest_path_tree.cout");
            // for (size_t i {0}; i < facility_shortest_path_tree.size(); ++i) {
            //     g << std::scientific 
            //     << std::setprecision(std::numeric_limits<double>::max_digits10) 
            //     << i << " " << facility_shortest_path_tree.at(i).first << " " << facility_shortest_path_tree.at(i).second << std::endl;
            // }
            // g.close();
            std::vector<std::pair<Net_2::vertex_descriptor, double>> facility_shortest_path_tree = solver_ptr->net_fslp.get_facility_shortest_path_tree();
            std::ofstream g("/home/workspace/data/simulation_UTKomaba2/facility_shortest_path_tree.cout");
            for (size_t i {0}; i < facility_shortest_path_tree.size(); ++i) {
                g << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << i << " " << facility_shortest_path_tree.at(i).first << " " << facility_shortest_path_tree.at(i).second << std::endl;
            }
            g.close();

            // サインの被覆木の書き出し
            // std::unordered_map<Net_2::vertex_descriptor, 
            //                    std::vector<std::pair<Net_2::vertex_descriptor, double>>
            // > sign_coverage_trees = net_fslp.get_sign_coverage_trees();
            // for (const auto& [sign, coverage_tree] : sign_coverage_trees) {
            //     std::ofstream h("/home/workspace/data/simulation_UTKomaba2/sign_coverage_tree_" + std::to_string(sign) + ".cout");
            //     for (size_t i {0}; i < coverage_tree.size(); ++i) {
            //         h << std::scientific 
            //         << std::setprecision(std::numeric_limits<double>::max_digits10) 
            //         << "line "
            //         << (*(net_fslp.net_ptr))[sign]->x() << "," << (*(net_fslp.net_ptr))[sign]->y() << ",0.0" << " "
            //         << (*(net_fslp.net_ptr))[coverage_tree.at(i).first]->x() << "," << (*(net_fslp.net_ptr))[coverage_tree.at(i).first]->y() << ",0.0" << " " << std::endl;
            //     }
            //     h.close();
            // }

            // 基点の最短経路木の書き出し
            // std::vector<std::pair<Net_2::vertex_descriptor, double>> anchor_shortest_path_tree = net_fslp.get_anchor_shortest_path_tree();
            // std::ofstream k("/home/workspace/data/simulation_UTKomaba2/anchor_shortest_path_tree.cout");
            // for (size_t i {0}; i < anchor_shortest_path_tree.size(); ++i) {
            //     k << std::scientific 
            //     << std::setprecision(std::numeric_limits<double>::max_digits10) 
            //     << i << " " << anchor_shortest_path_tree.at(i).first << " " << anchor_shortest_path_tree.at(i).second << std::endl;
            // }
            // k.close();
            std::vector<std::pair<Net_2::vertex_descriptor, double>> anchor_shortest_path_tree = solver_ptr->net_fslp.get_anchor_shortest_path_tree();
            std::ofstream k("/home/workspace/data/simulation_UTKomaba2/anchor_shortest_path_tree.cout");
            for (size_t i {0}; i < anchor_shortest_path_tree.size(); ++i) {
                k << std::scientific 
                << std::setprecision(std::numeric_limits<double>::max_digits10) 
                << i << " " << anchor_shortest_path_tree.at(i).first << " " << anchor_shortest_path_tree.at(i).second << std::endl;
            }
            k.close();

            break;
        }
        case 18: {
            // Sign-Guided Facility Location Problem のテスト
            std::cout << "===== Test of Sign-Guided Facility Location Problem =====" << std::endl;

            typedef std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> Facilities_Signs_Pair;

            //* データフォルダの入力
            std::string data_folder_path;
            std::cout << "Enter the data folder path: ";
            std::cin >> data_folder_path;

            //* 入力情報の読み込み
            Polygon_2 domain;                                           // 対象領域
            std::vector<std::shared_ptr<Obstacle_2>> walls;         // 壁（通過不可、不可視）
            std::vector<std::shared_ptr<Obstacle_2>> barriers;          // 障壁（通過不可、可視）
            std::vector<std::shared_ptr<Obstacle_2>> domain_segments;   // 対象領域の外形線
            std::vector<Point_2> anchors;                           // 拠点
            Point_2 inner_point;                                        // 対象領域内部にある点
            std::vector<Point_2> default_facility_points;                    // 現状のサービス供給点の座標
            std::vector<Point_2> default_sign_points;                    // 現状のサービス供給点の座標

            std::string input_data_folder = data_folder_path + "/input/";
            std::string domain_f_path = input_data_folder + "domain.cin";
            std::string walls_f_path = input_data_folder + "walls.cin";
            std::string barriers_f_path = input_data_folder + "barriers.cin";
            std::string default_facility_points_f_path = input_data_folder + "facilities.cin";
            std::string default_sign_points_f_path = input_data_folder + "signs.cin";
            std::string anchors_f_path = input_data_folder + "anchors.cin";
            std::string inner_point_f_path = input_data_folder + "inner_point.cin";

            // 対象領域
            domain = Net_2::read_domain(domain_f_path);
            
            // 障害物
            walls = Obstacle_2::read_obstacles(walls_f_path);
            barriers = Obstacle_2::read_obstacles(barriers_f_path);
            domain_segments = Obstacle_2::convert_polygon(domain, 
                                            false, 
                                            false, 
                                            true, 
                                            Obstacle_2::DOMAIN_NAME);

            std::vector<std::shared_ptr<Obstacle_2>> obstacles;
            obstacles.insert(obstacles.end(), walls.begin(), walls.end());
            obstacles.insert(obstacles.end(), barriers.begin(), barriers.end());
            obstacles.insert(obstacles.end(), domain_segments.begin(), domain_segments.end());
            
            // 内部点
            std::ifstream inner_point_file(inner_point_f_path);
            double x, y;
            inner_point_file >> x >> y;
            inner_point = Point_2(x, y);
            inner_point_file.close();

            // サービス供給点
            std::ifstream default_facility_points_file(default_facility_points_f_path);

            if (!default_facility_points_file.is_open()) {
                std::cerr << "Could not open the default facility points file!" << std::endl;
            } 

            std::string fline;
            double fx;
            double fy;
            while (std::getline(default_facility_points_file, fline)) {
                std::istringstream fline_stream(fline);
                fline_stream >> fx >> fy;
                default_facility_points.emplace_back(fx, fy);
            }
            default_facility_points_file.close();
        
            // サイン
            std::ifstream default_sign_points_file(default_sign_points_f_path);

            if (!default_sign_points_file.is_open()) {
                std::cerr << "Could not open the default sign points file!" << std::endl;
            } 

            std::string sline;
            double sx;
            double sy;
            while (std::getline(default_sign_points_file, sline)) {
                std::istringstream sline_stream(sline);
                sline_stream >> sx >> sy;
                default_sign_points.emplace_back(sx, sy);
            }
            default_sign_points_file.close();

            // 拠点
            std::ifstream anchors_file(anchors_f_path);

            if (!anchors_file.is_open()) {
                std::cerr << "Could not open the anchors file!" << std::endl;
            }

            std::string aline;
            double ax;
            double ay;
            while (std::getline(anchors_file, aline)) {
                std::istringstream aline_stream(aline);
                aline_stream >> ax >> ay;
                anchors.emplace_back(ax, ay);
            }
            anchors_file.close();

            // ランダムドロネー網の初期化
            std::cout << "initializing" << std::endl;
            rDn_2 rdn(50000, domain);
            rdn.initialize();
            rdn.disconnect_edges(obstacles);

            std::shared_ptr<Net_2> rdn_ptr = std::make_shared<rDn_2>(rdn);
            Net_SGFLP net_sgflp(rdn_ptr);
            net_sgflp.set_facility_visible_length(10000.0); 
            net_sgflp.set_sign_visible_length(50000.0); 
            net_sgflp.set_anchor_visible_length(100000.0); 
            net_sgflp.set_demands(inner_point);
            net_sgflp.initialize_facilities(default_facility_points);
            net_sgflp.initialize_signs(default_sign_points);
            net_sgflp.initialize_anchors(anchors);
            net_sgflp.initialize_trees();
            net_sgflp.initialize_assignments();
            
            // 割当の作成
            std::cout << "building trees and assignments" << std::endl;
            size_t optim_mode = SGFLP_SA::MODE_MINSUM;
            std::shared_ptr<SGFLP_SA> solver_ptr = std::make_shared<SGFLP_SA>(net_sgflp);
            Facilities_Signs_Pair default_solution = std::make_pair(net_sgflp.get_facilities(), net_sgflp.get_signs());
            double cost = solver_ptr->evaluate_function(default_solution, optim_mode);

            // 保存先の設定
            std::string output_data_folder = data_folder_path + "/output/";
            // ディレクトリがなければ作る
            if (!std::filesystem::exists(output_data_folder)) {
                std::filesystem::create_directories(output_data_folder);
            }

            size_t case_num {0};
            auto case_folder = [&]() {return output_data_folder + "case_" + std::to_string(case_num) + "/";};
            auto write_test_result = [&]() {
                
                // ディレクトリがなければ作る
                if (!std::filesystem::exists(case_folder())) {
                    std::filesystem::create_directories(case_folder());
                }
                
                std::string node_f_path {case_folder() + "nodes.cout"};
                std::string edge_f_path {case_folder() + "edges.cout"};
                std::string adjacency_f_path {case_folder() + "adjacency.cout"};
                std::ofstream facilities_f(case_folder() + "facilities.cout");
                std::ofstream signs_f(case_folder() + "signs.cout");
                std::ofstream anchors_f(case_folder() + "anchors.cout");
                std::ofstream facility_assignment_to_demand_f(case_folder() + "facility_assignment_to_demand.cout");
                std::ofstream sign_assignment_to_demand_f(case_folder() + "sign_assignment_to_demand.cout");
                std::ofstream anchor_assignment_to_demand_f(case_folder() + "anchor_assignment_to_demand.cout");
                std::ofstream navigation_assignment_f(case_folder() + "navigation_assignment.cout");
                std::ofstream anchor_shortest_path_tree_f(case_folder() + "anchor_shortest_path_tree.cout");
                std::ofstream paths_f(case_folder() + "paths.cout");

                // ネットワークの書き出し
                rdn.write_nodes(node_f_path);
                rdn.write_edges(edge_f_path);
                rdn.write_adjacency(adjacency_f_path, Net_2::MODE_ROUTE);

                // エンティティの書き出し
                for (const auto& facility : solver_ptr->net_sgflp.get_facilities()) {
                    facilities_f 
                    << std::scientific << std::setprecision(std::numeric_limits<double>::max_digits10)
                    << (*(solver_ptr->net_sgflp.net_ptr))[facility]->x() << "," << (*(solver_ptr->net_sgflp.net_ptr))[facility]->y() << ",0.0" << std::endl;
                }
                for (const auto& sign : solver_ptr->net_sgflp.get_signs()) {
                    signs_f 
                    << std::scientific << std::setprecision(std::numeric_limits<double>::max_digits10)
                    << (*(solver_ptr->net_sgflp.net_ptr))[sign]->x() << "," << (*(solver_ptr->net_sgflp.net_ptr))[sign]->y() << ",0.0" << std::endl;
                }
                for (const auto& anchor : solver_ptr->net_sgflp.get_anchors()) {
                    anchors_f 
                    << std::scientific << std::setprecision(std::numeric_limits<double>::max_digits10)
                    << (*(solver_ptr->net_sgflp.net_ptr))[anchor]->x() << "," << (*(solver_ptr->net_sgflp.net_ptr))[anchor]->y() << ",0.0" << std::endl;
                }
                
                // サービス供給点の割当の確認
                std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> facility_assignment_to_demand = solver_ptr->net_sgflp.get_facility_assignment_to_demand();
                for (const auto& [demand, faility] : facility_assignment_to_demand) {
                    if (demand == faility) continue;

                    facility_assignment_to_demand_f
                    << demand << " "
                    << faility << std::endl;
                }

                // サインの割当の確認
                std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> sign_assignment_to_demand = solver_ptr->net_sgflp.get_sign_assignment_to_demand();
                for (const auto& [demand, sign] : sign_assignment_to_demand) {
                    if (demand == sign) continue;

                    sign_assignment_to_demand_f
                    << demand << " "
                    << sign << std::endl;
                }

                // 拠点の割当の確認
                std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> anchor_assignment_to_demand = solver_ptr->net_sgflp.get_anchor_assignment_to_demand();
                for (const auto& [demand, anchor] : anchor_assignment_to_demand) {
                    if (demand == anchor) continue;

                    anchor_assignment_to_demand_f
                    << demand << " "
                    << anchor << std::endl;
                }

                // 経路割当の確認
                std::unordered_map<Net_2::vertex_descriptor, Net_2::vertex_descriptor> navigation_assignment = solver_ptr->net_sgflp.get_navigation_assignment();
                for (const auto& [entity1, entity2] : navigation_assignment) {
                    if (entity1 == entity2) continue;

                    navigation_assignment_f
                    << entity1 << " "
                    << entity2 << std::endl;
                }

                // 拠点の最短経路木の確認
                std::vector<std::pair<Net_2::vertex_descriptor, double>> anchor_shortest_path_tree =
                    solver_ptr->net_sgflp.get_anchor_shortest_path_tree();
                for (size_t i {0}; i < anchor_shortest_path_tree.size(); ++i) {
                    anchor_shortest_path_tree_f
                    << anchor_shortest_path_tree.at(i).first << " "
                    << anchor_shortest_path_tree.at(i).second << std::endl;
                }      
                
                // 需要点ごとの経路の確認
                std::unordered_map<Net_2::vertex_descriptor, std::tuple<size_t, double, std::vector<Net_2::vertex_descriptor>>> paths;
                for (const auto& demand : solver_ptr->net_sgflp.get_demands()) {
                    std::pair<size_t, std::vector<Net_2::vertex_descriptor>> result_path = solver_ptr->net_sgflp.calculate_path(demand);
                    std::pair<size_t, double> result_cost = solver_ptr->net_sgflp.calculate_cost(demand);

                    if (result_path.first != result_cost.first) {
                        throw std::runtime_error("Pattern mismatch for demand " + std::to_string(demand) + ": path length = " + std::to_string(result_path.first) + ", calculated cost = " + std::to_string(result_cost.second));
                    }
                    paths[demand] = std::make_tuple(result_path.first, result_cost.second, result_path.second);
                }

                for (const auto& [demand, path_info] : paths) {
                    paths_f << demand << " ";
                    
                    const auto& [type, cost, path] = path_info;
                    
                    paths_f << type << " ";
                    
                    paths_f
                    << std::scientific << std::setprecision(std::numeric_limits<double>::max_digits10)
                    << cost << " ";
                    
                    for (const auto& vertex : path) {
                        paths_f << " " << vertex;
                    }
                    
                    paths_f << std::endl;
                }
            };
            
            // 初期解の書き出し
            write_test_result();

            // 解の改善
            //* 焼きなまし法のハイパーパラメータの設定
            double init_temperature = 1000000.0;     // 初期温度
            double cooling_rate = 0.999;          // 冷却率
            double max_iter = 100;               // 最大反復回数

            //* 出力の設定
            bool show_progress = false;
            bool logging = true;

            //* 焼きなまし法の実行
            Simulated_Annealing<std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>> sa(
                init_temperature,    
                cooling_rate,      
                max_iter,       
                [solver_ptr, optim_mode](const std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> solution){
                    return solver_ptr->evaluate_function(solution, optim_mode);
                }, 
                [solver_ptr](const std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>& current_solution){
                    return solver_ptr->generate_neighbor_function_with_jump(current_solution);
                }
            );

            // 求解
            std::cout << "optimizing" << std::endl;
            std::string log_file_name = output_data_folder + "log.cout";
            std::ofstream log_file(log_file_name);

            Facilities_Signs_Pair initial_solution = std::make_pair(net_sgflp.get_facilities(), net_sgflp.get_signs());
            Facilities_Signs_Pair best_solution = sa.solve(initial_solution, show_progress, logging, &log_file);

            // 最適解の書き出し
            case_num++;
            write_test_result();

            break;

        }
        case 19: {
            //** Sign-Guided Facility Location Planning **//
            typedef std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> Facilities_Signs_Pair;

            const bool rerun_zero_facilities =
                argc > 2 && std::string(argv[2]) == "--rerun-zero-facilities";
            if (argc > 3 || (argc > 2 && !rerun_zero_facilities)) {
                std::cerr << "Usage: " << argv[0] << " 19 [--rerun-zero-facilities]" << std::endl;
                return 1;
            }

            //* データフォルダの入力
            std::string data_folder_path;
            std::cout << "Enter the data folder path: ";
            std::cin >> data_folder_path;

            //* 並列数
            std::cout << "Enter the number of threads: ";
            int thread_num;
            std::cin >> thread_num;
            if (thread_num <= 0 || thread_num > omp_get_max_threads()) {
                std::cerr << "Invalid number of threads. Using maximum available threads: " << omp_get_max_threads() << std::endl;
                thread_num = omp_get_max_threads();
            }
            omp_set_num_threads(thread_num);

            //* どのエンティティも不可視のときのコスト計算方法
            std::string anchor_cost_mode;
            do {
                std::cout << "Select uncovered-demand anchor cost (best/average): ";
                std::cin >> anchor_cost_mode;
                if (anchor_cost_mode != "best" && anchor_cost_mode != "average") {
                    std::cerr << "Invalid option. Enter 'best' or 'average'." << std::endl;
                }
            } while (anchor_cost_mode != "best" && anchor_cost_mode != "average");
            const bool knowing_closest_anchor = anchor_cost_mode == "best";

            //* 需要点のサンプリング方法の選択
            std::string sampling_policy_name;
            do {
                std::cout << "Select demand sampling policy (fixed/resampled): ";
                if (!(std::cin >> sampling_policy_name)) {
                    return 1;
                }
                if (sampling_policy_name != "fixed" && sampling_policy_name != "resampled") {
                    std::cerr << "Invalid option. Enter 'fixed' or 'resampled'." << std::endl;
                }
            } while (sampling_policy_name != "fixed" && sampling_policy_name != "resampled");
            const auto sampling_policy = sampling_policy_name == "fixed"
                ? SGFLP_SA::Sampling_Policy::Fixed
                : SGFLP_SA::Sampling_Policy::Resampled;

            //* 入力情報の読み込み
            Polygon_2 domain;                                           // 対象領域
            std::vector<std::shared_ptr<Obstacle_2>> walls;             // 壁（通過不可、不可視）
            std::vector<std::shared_ptr<Obstacle_2>> barriers;          // 障壁（通過不可、可視）
            std::vector<std::shared_ptr<Obstacle_2>> domain_segments;   // 対象領域の外形線
            std::vector<Point_2> anchors;                               // 拠点
            Point_2 inner_point;                                        // 対象領域内部にある点

            std::string input_data_folder = data_folder_path + "/input/";
            std::string domain_f_path = input_data_folder + "domain.cin";
            std::string walls_f_path = input_data_folder + "walls.cin";
            std::string barriers_f_path = input_data_folder + "barriers.cin";
            std::string anchors_f_path = input_data_folder + "anchors.cin";
            std::string inner_point_f_path = input_data_folder + "inner_point.cin";

            //* 出力先の設定
            std::string log_data_folder = data_folder_path + "/log/" + anchor_cost_mode + "/" + sampling_policy_name + "/";
            std::string output_data_folder = data_folder_path + "/output/" + anchor_cost_mode + "/" + sampling_policy_name + "/";

            if (!std::filesystem::exists(log_data_folder)) {
                std::filesystem::create_directories(log_data_folder);
            }
            if (!std::filesystem::exists(output_data_folder)) {
                std::filesystem::create_directories(output_data_folder);
            }


            // 対象領域
            domain = Net_2::read_domain(domain_f_path);
            
            // 障害物
            walls = Obstacle_2::read_obstacles(walls_f_path);
            barriers = Obstacle_2::read_obstacles(barriers_f_path);
            domain_segments = Obstacle_2::convert_polygon(domain, 
                                            false, 
                                            false, 
                                            true, 
                                            Obstacle_2::DOMAIN_NAME);

            std::vector<std::shared_ptr<Obstacle_2>> obstacles;
            obstacles.insert(obstacles.end(), walls.begin(), walls.end());
            obstacles.insert(obstacles.end(), barriers.begin(), barriers.end());
            obstacles.insert(obstacles.end(), domain_segments.begin(), domain_segments.end());

            // 拠点
            std::ifstream anchors_file(anchors_f_path);

            if (!anchors_file.is_open()) {
                std::cerr << "Could not open the anchors file!" << std::endl;
            }

            std::string aline;
            double ax;
            double ay;
            while (std::getline(anchors_file, aline)) {
                std::istringstream aline_stream(aline);
                aline_stream >> ax >> ay;
                anchors.emplace_back(ax, ay);
            }
            anchors_file.close();

            // 内部点
            std::ifstream inner_point_file(inner_point_f_path);
            double x, y;
            inner_point_file >> x >> y;
            inner_point = Point_2(x, y);
            inner_point_file.close();


            //* 焼きなまし法のハイパーパラメータの設定
            Simulated_Annealing_Parameters sa_parameters {
                1.0e9,  // 初期温度 //TODO 評価関数に応じてアジャスト
                0.995,  // 冷却率
                2000,   // 最大反復回数 //TODO 収束曲線を見てアジャスト
                1000,   // 最低反復回数
                100     // 最大改善なし反復回数
            };

            //* 試行するパラメータセット
            size_t optim_mode = SGFLP_SA::MODE_MINSUM;
            size_t rDn_size = 200000;               //TODO 平均エッジ長さに応じてアジャスト
            const size_t rdn_seed = 17;
            size_t trial_num = 5;
            std::vector<size_t> facility_nums = {2, 4, 8, 0};
            std::vector<size_t> sign_nums = {3, 9, 27, 0};
            std::vector<double> facility_visible_ranges = {0.0, 15000.0, 30000.0, 60000.0};
            std::vector<double> sign_visible_ranges = {15000.0, 30000.0, 60000.0};
            std::vector<double> anchor_visible_ranges = {100000.0};

            std::vector<std::tuple<size_t, size_t, double, double, double, size_t>> parameter_sets;
            parameter_sets.reserve(
                facility_nums.size() *
                sign_nums.size() *
                facility_visible_ranges.size() *
                sign_visible_ranges.size() *
                anchor_visible_ranges.size() *
                trial_num
            );

            for (const auto& facility_num : facility_nums) {
                for (const auto& sign_num : sign_nums) {
                    const std::vector<double> facility_visible_candidates =
                        (facility_num == 0) ? std::vector<double>{-1.0} : facility_visible_ranges;
                    const std::vector<double> sign_visible_candidates =
                        (sign_num == 0) ? std::vector<double>{-1.0} : sign_visible_ranges;

                    for (const auto& facility_visible_range : facility_visible_candidates) {
                        for (const auto& sign_visible_range : sign_visible_candidates) {

                            for (const auto& anchor_visible_range : anchor_visible_ranges) {
                                for (size_t trial {0}; trial < trial_num; trial++) {
                                    parameter_sets.emplace_back(
                                        facility_num,
                                        sign_num,
                                        facility_visible_range,
                                        sign_visible_range,
                                        anchor_visible_range,
                                        trial
                                    );
                                }
                            }
                        }
                    }
                }
            }

            // スレッドごとに同一条件のランダムドロネー網を1つ準備し、全試行で再利用する
            //!rDnに依存するばらつきを測ることはできない
            std::vector<std::shared_ptr<Net_2>> rdn_ptrs(static_cast<size_t>(thread_num));
            #pragma omp parallel for schedule(static)
            for (int thread_id = 0; thread_id < thread_num; ++thread_id) {
                Random_Engine::set_seed(rdn_seed);
                auto& rng = Random_Engine::get_engine();
                rDn_2 rdn(rDn_size, domain);
                rdn.initialize(rng);
                rdn.disconnect_edges(obstacles);
                std::shared_ptr<Net_2> rdn_ptr = std::make_shared<rDn_2>(rdn);
                rdn_ptrs.at(static_cast<size_t>(thread_id)) = rdn_ptr;

                // 平均エッジ長の確認
                double total_edge_length = 0.0;
                Net_2::edge_iterator eit, eit_end;
                for (boost::tie(eit, eit_end) = boost::edges(*rdn_ptr); eit != eit_end; ++eit) {
                    auto src = boost::source(*eit, *rdn_ptr);
                    auto tgt = boost::target(*eit, *rdn_ptr);
                    auto src_p = (*rdn_ptr)[src];
                    auto tgt_p = (*rdn_ptr)[tgt];
                    double edge_length = std::sqrt(
                        std::pow(src_p->x() - tgt_p->x(), 2) + 
                        std::pow(src_p->y() - tgt_p->y(), 2)
                    );
                    total_edge_length += edge_length;
                }

                size_t num_vertices = boost::num_vertices(*rdn_ptr);
                double num_edges = boost::num_edges(*rdn_ptr);
                double avg_edge_length = (num_edges > 0) ? total_edge_length / num_edges : 0.0;

                std::cout << " rDn for seed " << rdn_seed
                          << " is generated (num_vertices=" << num_vertices 
                          << ", num_edges=" << num_edges 
                          << ", avg_edge_length=" << avg_edge_length << ")" 
                          << std::endl;
            }

            //* 出力の設定
            bool show_progress = false;
            bool logging = true;

            std::string parameter_table_path = output_data_folder + "parameters.csv";
            std::string result_table_path = output_data_folder + "experiment_results.csv";
            std::string solution_table_path = output_data_folder + "solutions.csv";

            const bool parameter_table_has_data =
                std::filesystem::exists(parameter_table_path) && std::filesystem::file_size(parameter_table_path) > 0;
            const bool result_table_has_data =
                std::filesystem::exists(result_table_path) && std::filesystem::file_size(result_table_path) > 0;
            const bool solution_table_has_data =
                std::filesystem::exists(solution_table_path) && std::filesystem::file_size(solution_table_path) > 0;

            std::ofstream parameter_table(parameter_table_path, std::ios::app);
            std::ofstream result_table(result_table_path, std::ios::app);
            std::ofstream solution_table(solution_table_path, std::ios::app);
            
            if (!parameter_table.is_open()) {
                std::cerr << "Failed to open parameter_table\n";
            }
            if (!result_table.is_open()) {
                std::cerr << "Failed to open result_table\n";
            }
            if (!solution_table.is_open()) {
                std::cerr << "Failed to open solution_table\n";
            }
            
            parameter_table << std::scientific
                        << std::setprecision(std::numeric_limits<double>::max_digits10);
            result_table << std::scientific
                        << std::setprecision(std::numeric_limits<double>::max_digits10);
            solution_table << std::scientific
                        << std::setprecision(std::numeric_limits<double>::max_digits10);

            if (!parameter_table_has_data) {
                parameter_table
                    << "solution_id,"
                    << "init_temperature,"
                    << "cooling_rate,"
                    << "max_iter,"
                    << "min_iter,"
                    << "max_no_improvement,"
                    << "mode,"
                    << "rDn_size,"
                    << "seed,"
                    << "trial,"
                    << "#facility,"
                    << "vis_range_facility,"
                    << "#sign,"
                    << "vis_range_sign,"
                    << "vis_range_anchor,"
                    << std::endl;
            }

            if (!result_table_has_data) {
                result_table
                    << "solution_id,"
                    << "seed,"
                    << "trial,"
                    << "cost,"
                    << "runtime"
                    << std::endl;
            }

            if (!solution_table_has_data) {
                solution_table
                    << "solution_id,"
                    << "seed,"
                    << "trial,"
                    << "type,"
                    << "node_id,"
                    << "x,"
                    << "y,"
                    << "z"
                    << std::endl;
            }

            auto write_nodes = [](
                std::ofstream& solution_table,
                const std::shared_ptr<SGFLP_SA> solver_ptr, 
                const size_t solution_id,
                                const size_t seed, 
                                const int trial, 
                                const std::string& type, 
                const auto& container) 
            {
                for (const auto& id : container) {

                    Node_2 node = *((*(solver_ptr->net_sgflp.net_ptr))[id]);

                    solution_table
                        << solution_id << ","
                        << seed << ","
                        << trial << ","
                        << type << ","
                        << id << ","
                        << node.x() << ","
                        << node.y() << ","
                        << "0.0"
                        << std::endl;
                }
            };

            // distribution table の書き出し関数
            auto write_distribution = [&](
                std::ofstream& distribution_table,
                const std::shared_ptr<SGFLP_SA> solver_ptr, 
                const size_t solution_id,
                const size_t seed, 
                const int trial) 
            {
                distribution_table
                    << "solution_id,"
                    << "seed,"
                    << "trial,"
                    << "node_id,"
                    << "x,"
                    << "y,"
                    << "z,"
                    << "accessibility,"
                    << "pattern"
                    << std::endl;

                for (const auto& demand : solver_ptr->net_sgflp.get_demands()) {
                    std::pair<size_t, double> accessibility = solver_ptr->net_sgflp.calculate_cost(
                        demand,
                        solver_ptr->knowing_closest_anchor
                    );

                    distribution_table
                        << solution_id << ","
                        << seed << ","
                        << trial << ","
                        << demand << ","
                        << (*solver_ptr->net_sgflp.net_ptr)[demand]->x() << ","
                        << (*solver_ptr->net_sgflp.net_ptr)[demand]->y() << ","
                        << "0.0" << ","
                        << accessibility.second << ","
                        << accessibility.first
                        << '\n';
                }
            };

            //* 進行状況出力
            size_t total_tasks = rerun_zero_facilities
                ? static_cast<size_t>(std::count_if(
                    parameter_sets.begin(), parameter_sets.end(),
                    [](const auto& parameters) { return std::get<0>(parameters) == 0; }))
                : parameter_sets.size(); // パラメータセット数

            if (rerun_zero_facilities) {
                std::cout << "Running " << total_tasks
                          << " corrected facility=0 trials; preserving existing results."
                          << std::endl;
            }
            std::size_t finished_tasks = 0;
            std::size_t executed_tasks = 0;
            auto global_start = std::chrono::steady_clock::now();

            // 正常終了時のCSVサイズを完了記録に保存する。
            auto record_completion = [](const std::string& distribution_file) {
                std::ofstream completion_file(distribution_file + ".done", std::ios::trunc);
                completion_file << std::filesystem::file_size(distribution_file) << '\n';
                completion_file.close();
                return !completion_file.fail();
            };

            //* 実行

            // パラメータセットごとに最適化
            #pragma omp parallel for schedule(dynamic)
            for (int p_i = 0; p_i < static_cast<int>(parameter_sets.size()); ++p_i) {
                const auto& param_set = parameter_sets.at(p_i);
                size_t facility_num;
                size_t sign_num;
                double facility_visible_range;
                double sign_visible_range;
                double anchor_visible_range;
                size_t trial;
                std::tie(
                    facility_num,
                    sign_num,
                    facility_visible_range,
                    sign_visible_range,
                    anchor_visible_range,
                    trial
                ) = param_set;

                if (rerun_zero_facilities && facility_num != 0) {
                    continue;
                }

                const int thread_id = omp_get_thread_num();
                const size_t seed = rdn_seed;
                const size_t original_solution_id = seed * 1000000 + static_cast<size_t>(p_i) + 1;
                const size_t current_solution_id = original_solution_id +
                    (rerun_zero_facilities ? parameter_sets.size() : 0);

                // スレッドローカル乱数エンジンのシードを試行ごとに分離
                Random_Engine::set_seed(static_cast<unsigned int>(original_solution_id));

                // 実行済みならスキップ
                std::string current_distribution_file = output_data_folder +
                                                        "distribution_" +
                                                        anchor_cost_mode + "_" +
                                                        std::to_string(facility_num) +
                                                        "_" +
                                                        std::to_string(facility_visible_range) +
                                                        "_" +
                                                        std::to_string(sign_num) +
                                                        "_" +
                                                        std::to_string(sign_visible_range) +
                                                        "_" +
                                                        std::to_string(anchor_visible_range) +
                                                        "_" +
                                                        std::to_string(trial) +
                                                        (rerun_zero_facilities ? "_facility0_fixed" : "") +
                                                        ".csv";

                bool trial_complete = false;
                if (std::filesystem::exists(current_distribution_file)) {
                    // 完了記録とCSVサイズが一致する試行だけスキップする。記録がなければ再実行する。
                    std::ifstream completion_file(current_distribution_file + ".done");
                    std::uintmax_t completed_size = 0;
                    trial_complete = (completion_file >> completed_size) &&
                        completed_size == std::filesystem::file_size(current_distribution_file);
                }
                if (trial_complete) {
                    #pragma omp critical
                    std::cout << "Skipping facility_num=" << facility_num
                                << ", facility_visible_range=" << facility_visible_range
                                << ", sign_num=" << sign_num
                                << ", sign_visible_range=" << sign_visible_range
                                << ", anchor_visible_range=" << anchor_visible_range
                                << ", trial=" << trial
                                << " (completed: " << current_distribution_file << ")" << std::endl;

                    #pragma omp atomic update
                    ++finished_tasks;
                    continue;
                }

                // ランダムドロネー網の読み込み
                std::shared_ptr<Net_2> rdn_trial_ptr = rdn_ptrs.at(static_cast<size_t>(thread_id));

                // ソルバの設定
                Net_SGFLP net_sgflp(rdn_trial_ptr);
                net_sgflp.set_facility_visible_length(facility_visible_range);
                net_sgflp.set_sign_visible_length(sign_visible_range);
                net_sgflp.set_anchor_visible_length(anchor_visible_range);
                net_sgflp.set_demands(inner_point);
                net_sgflp.initialize_anchors(anchors); // 拠点は不変なので先に初期化
                net_sgflp.initialize_facilities(facility_num);
                net_sgflp.initialize_signs(sign_num);
                net_sgflp.initialize_trees();
                net_sgflp.initialize_assignments();

                Facilities_Signs_Pair initial_solution = std::make_pair(net_sgflp.get_facilities(), net_sgflp.get_signs());
                std::shared_ptr<SGFLP_SA> solver_ptr = std::make_shared<SGFLP_SA>(
                    net_sgflp,
                    0.1,
                    0.33,
                    knowing_closest_anchor,
                    sampling_policy
                );  //TODO サンプリング率の調整

                Simulated_Annealing<std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>> sa(
                    sa_parameters,
                    [solver_ptr, optim_mode](const std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> solution){
                        return solver_ptr->evaluate_function(solution, optim_mode);
                    },
                    [solver_ptr](const std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>& current_solution){
                        return solver_ptr->generate_neighbor_function_with_jump(current_solution);
                    }
                );

                // 求解
                std::string log_file_name = log_data_folder + "log_fslp_" + std::to_string(current_solution_id) + ".cout";
                std::ofstream log_file(log_file_name);

                auto start = std::chrono::high_resolution_clock::now();
                Facilities_Signs_Pair best_solution;
                if (facility_num == 0 && sign_num == 0) {
                    // サービス供給点、サインがない場合、解の改善のしようがない
                    best_solution = initial_solution;
                } else {
                    best_solution = sa.solve(initial_solution, show_progress, logging, &log_file);
                }
                
                auto end = std::chrono::high_resolution_clock::now();

                // 結果の記録
                double cost = solver_ptr->evaluate_function(best_solution, optim_mode, true);
                auto runtime = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();

                // 共有の集約CSVは排他区間で書き込み、全ストリームの成功状態を保存する。
                bool summary_written = false;
                #pragma omp critical(case19_io)
                {
                    parameter_table
                        << current_solution_id << ","
                        << sa_parameters.initial_temperature << ","
                        << sa_parameters.cooling_rate << ","
                        << sa_parameters.max_iteration << ","
                        << sa_parameters.min_iteration << ","
                        << sa_parameters.max_no_improvement << ","
                        << optim_mode << ","
                        << rDn_size << ","
                        << seed << ","
                        << trial << ","
                        << facility_num << ","
                        << facility_visible_range << ","
                        << sign_num << ","
                        << sign_visible_range << ","
                        << anchor_visible_range
                        << std::endl;
                    parameter_table.flush();

                    result_table
                        << current_solution_id << ","
                        << seed << ","
                        << trial << ","
                        << cost << ","
                        << runtime
                        << std::endl;
                    result_table.flush();

                    write_nodes(solution_table, solver_ptr, current_solution_id, seed, trial, "facility", best_solution.first);
                    write_nodes(solution_table, solver_ptr, current_solution_id, seed, trial, "sign", best_solution.second);
                    write_nodes(solution_table, solver_ptr, current_solution_id, seed, trial, "anchor", solver_ptr->net_sgflp.get_anchors());
                    solution_table.flush();
                    summary_written = parameter_table.good() && result_table.good() && solution_table.good();
                }

                // 再実行では古い完了記録を除去し、既存名のdistribution CSVを上書きする。
                std::filesystem::remove(current_distribution_file + ".done");
                std::ofstream distribution_table(current_distribution_file);
                write_distribution(distribution_table, solver_ptr, current_solution_id, seed, trial);
                distribution_table.close();
                // 集約CSVとdistribution CSVの出力成功後だけ完了を記録する。
                // 失敗した試行は完了数に含めず、次回の実行で再試行する。
                if (!summary_written || distribution_table.fail() ||
                    !record_completion(current_distribution_file)) {
                    net_sgflp.clear();
                    #pragma omp critical(case19_io)
                    std::cerr << "Trial output incomplete: " << current_distribution_file << std::endl;
                    continue;
                }

                // 設定をもとに戻す
                net_sgflp.clear();

                // 進行状況
                size_t done;        // スキップを除く
                size_t finished;    // スキップを含む

                #pragma omp atomic capture
                finished = ++finished_tasks;

                #pragma omp atomic capture
                done = ++executed_tasks;

                auto now = std::chrono::steady_clock::now();
                double elapsed =
                    std::chrono::duration<double>(now - global_start).count();

                double rate = done / elapsed;
                double remaining = (total_tasks - finished) / rate;

                #pragma omp critical
                {
                std::cout << "\rProgress "
                            << finished_tasks << "/" << total_tasks
                            << " | ETA "
                            << remaining/60 << " min"
                            << std::flush;
                }

            }

            break;
        }
        case 20: {
            //** ボトルネックの特定 Sign-Guided Facility Location Planning **//
            typedef std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> Facilities_Signs_Pair;

            //* データフォルダの入力
            std::string data_folder_path;
            std::cout << "Enter the data folder path: ";
            std::cin >> data_folder_path;

            //* 並列数
            std::cout << "Enter the number of threads: ";
            int thread_num;
            std::cin >> thread_num;
            if (thread_num <= 0 || thread_num > omp_get_max_threads()) {
                std::cerr << "Invalid number of threads. Using maximum available threads: " << omp_get_max_threads() << std::endl;
                thread_num = omp_get_max_threads();
            }
            omp_set_num_threads(thread_num);

            //* 入力情報の読み込み
            Polygon_2 domain;                                           // 対象領域
            std::vector<std::shared_ptr<Obstacle_2>> walls;             // 壁（通過不可、不可視）
            std::vector<std::shared_ptr<Obstacle_2>> barriers;          // 障壁（通過不可、可視）
            std::vector<std::shared_ptr<Obstacle_2>> domain_segments;   // 対象領域の外形線
            std::vector<Point_2> anchors;                               // 拠点
            Point_2 inner_point;                                        // 対象領域内部にある点

            std::string input_data_folder = data_folder_path + "/input/";
            std::string domain_f_path = input_data_folder + "domain.cin";
            std::string walls_f_path = input_data_folder + "walls.cin";
            std::string barriers_f_path = input_data_folder + "barriers.cin";
            std::string anchors_f_path = input_data_folder + "anchors.cin";
            std::string inner_point_f_path = input_data_folder + "inner_point.cin";

            //* 出力先の設定
            std::string log_data_folder = data_folder_path + "/log/";
            std::string output_data_folder = data_folder_path + "/output/";

            if (!std::filesystem::exists(log_data_folder)) {
                std::filesystem::create_directories(log_data_folder);
            }
            if (!std::filesystem::exists(output_data_folder)) {
                std::filesystem::create_directories(output_data_folder);
            }


            // 対象領域
            domain = Net_2::read_domain(domain_f_path);
            
            // 障害物
            walls = Obstacle_2::read_obstacles(walls_f_path);
            barriers = Obstacle_2::read_obstacles(barriers_f_path);
            domain_segments = Obstacle_2::convert_polygon(domain, 
                                            false, 
                                            false, 
                                            true, 
                                            Obstacle_2::DOMAIN_NAME);

            std::vector<std::shared_ptr<Obstacle_2>> obstacles;
            obstacles.insert(obstacles.end(), walls.begin(), walls.end());
            obstacles.insert(obstacles.end(), barriers.begin(), barriers.end());
            obstacles.insert(obstacles.end(), domain_segments.begin(), domain_segments.end());

            // 拠点
            std::ifstream anchors_file(anchors_f_path);

            if (!anchors_file.is_open()) {
                std::cerr << "Could not open the anchors file!" << std::endl;
            }

            std::string aline;
            double ax;
            double ay;
            while (std::getline(anchors_file, aline)) {
                std::istringstream aline_stream(aline);
                aline_stream >> ax >> ay;
                anchors.emplace_back(ax, ay);
            }
            anchors_file.close();

            // 内部点
            std::ifstream inner_point_file(inner_point_f_path);
            double x, y;
            inner_point_file >> x >> y;
            inner_point = Point_2(x, y);
            inner_point_file.close();


            //* 焼きなまし法のハイパーパラメータの設定
            double init_temperature = 1000000.0;    // 初期温度 //TODO 評価関数に応じてアジャスト
            double cooling_rate = 0.999;            // 冷却率
            double max_iter = 10;                 // 最大反復回数  //TODO 収束曲線を見てアジャスト

            //* 試行するパラメータセット
            size_t optim_mode = SGFLP_SA::MODE_MINSUM;
            size_t rDn_size = 100000;
            std::vector<size_t> seeds {
                17,19,23//,29, 31, 37, 41, 43, 47, 53, 59, 61, 67, 71, 73,
                //79,83,89,97,101,103,107,109,113,127,131,137,139,149,151
            };
            size_t trial_num = 1;
            std::vector<size_t> facility_nums = {4, 8};
            std::vector<size_t> sign_nums = {4, 16, 32};
            std::vector<double> facility_visible_ranges = {0.0, 15000.0, 30000.0, 60000.0};
            std::vector<double> sign_visible_ranges = {15000.0, 30000.0, 60000.0};
            std::vector<double> anchor_visible_ranges = {100000.0};

            std::vector<std::tuple<size_t, size_t, double, double, double, size_t>> parameter_sets;
            parameter_sets.reserve(
                facility_nums.size() *
                sign_nums.size() *
                facility_visible_ranges.size() *
                sign_visible_ranges.size() *
                anchor_visible_ranges.size() *
                trial_num
            );

            for (const auto& facility_num : facility_nums) {
                for (const auto& sign_num : sign_nums) {
                    const std::vector<double> facility_visible_candidates =
                        (facility_num == 0) ? std::vector<double>{-1.0} : facility_visible_ranges;
                    const std::vector<double> sign_visible_candidates =
                        (sign_num == 0) ? std::vector<double>{-1.0} : sign_visible_ranges;

                    for (const auto& facility_visible_range : facility_visible_candidates) {
                        for (const auto& sign_visible_range : sign_visible_candidates) {

                            for (const auto& anchor_visible_range : anchor_visible_ranges) {
                                for (size_t trial {0}; trial < trial_num; trial++) {
                                    parameter_sets.emplace_back(
                                        facility_num,
                                        sign_num,
                                        facility_visible_range,
                                        sign_visible_range,
                                        anchor_visible_range,
                                        trial
                                    );
                                }
                            }
                        }
                    }
                }
            }

            //* 進行状況出力
            size_t total_tasks = seeds.size() * parameter_sets.size(); // シード数（= rDn の種類 = 試行回数）* パラメータセット数

            std::size_t finished_tasks = 0;
            auto global_start = std::chrono::steady_clock::now();

            //* 実行
            for (size_t s_i = 0; s_i < seeds.size(); s_i++) {

                size_t seed = seeds[s_i];

                #pragma omp critical
                std::cout << "seed " << seed
                        << " thread " << omp_get_thread_num()
                        << std::endl;

                Random_Engine::set_seed(seed);
                auto& rng = Random_Engine::get_engine();

                //* 出力の設定
                bool show_progress = false;
                bool logging = true;
                size_t solution_id {seed * 1000000};

                std::string seed_tag = "seed_" + std::to_string(seed);
                std::ofstream parameter_table(output_data_folder + "parameters_" + seed_tag + ".csv");
                std::ofstream result_table(output_data_folder + "experiment_results_" + seed_tag + ".csv");
                std::ofstream solution_table(output_data_folder + "solutions_" + seed_tag + ".csv");
                
                if (!parameter_table.is_open()) {
                    std::cerr << "Failed to open parameter_table\n";
                }
                if (!result_table.is_open()) {
                    std::cerr << "Failed to open result_table\n";
                }
                if (!solution_table.is_open()) {
                    std::cerr << "Failed to open solution_table\n";
                }
                
                parameter_table << std::scientific
                            << std::setprecision(std::numeric_limits<double>::max_digits10);
                result_table << std::scientific
                            << std::setprecision(std::numeric_limits<double>::max_digits10);
                solution_table << std::scientific
                            << std::setprecision(std::numeric_limits<double>::max_digits10);

                parameter_table
                    << "init_temperature,"
                    << "cooling_rate,"
                    << "max_iter,"
                    << "mode,"
                    << "rDn_size,"
                    << "solution_id,"
                    << "seed,"
                    << "trial,"
                    << "#facility,"
                    << "vis_range_facility,"
                    << "#sign,"
                    << "vis_range_sign,"
                    << "vis_range_anchor,"
                    << std::endl;

                result_table
                    << "solution_id,"
                    << "seed,"
                    << "trial,"
                    << "cost,"
                    << "runtime"
                    << std::endl;

                solution_table
                    << "solution_id,"
                    << "seed,"
                    << "trial,"
                    << "type,"
                    << "node_id,"
                    << "x,"
                    << "y,"
                    << "z"
                    << std::endl;

                auto write_nodes = [](
                    std::ofstream& solution_table,
                    const std::shared_ptr<SGFLP_SA> solver_ptr, 
                    const size_t solution_id,
                                    const size_t seed, 
                                    const int trial, 
                                    const std::string& type, 
                    const auto& container) 
                {
                    for (const auto& id : container) {

                        Node_2 node = *((*(solver_ptr->net_sgflp.net_ptr))[id]);

                        solution_table
                            << solution_id << ","
                            << seed << ","
                            << trial << ","
                            << type << ","
                            << id << ","
                            << node.x() << ","
                            << node.y() << ","
                            << "0.0"
                            << std::endl;
                    }
                };

                // distribution table の書き出し関数
                auto write_distribution = [&](
                    std::ofstream& distribution_table,
                    const std::shared_ptr<SGFLP_SA> solver_ptr, 
                    const size_t solution_id,
                    const size_t seed, 
                    const int trial) 
                {
                    distribution_table
                        << "solution_id,"
                        << "seed,"
                        << "trial,"
                        << "node_id,"
                        << "x,"
                        << "y,"
                        << "z,"
                        << "accessibility,"
                        << "pattern"
                        << std::endl;

                    for (const auto& demand : solver_ptr->net_sgflp.get_demands()) {
                        std::pair<size_t, double> accessibility = solver_ptr->net_sgflp.calculate_cost(demand);

                        distribution_table
                            << solution_id << ","
                            << seed << ","
                            << trial << ","
                            << demand << ","
                            << (*solver_ptr->net_sgflp.net_ptr)[demand]->x() << ","
                            << (*solver_ptr->net_sgflp.net_ptr)[demand]->y() << ","
                            << "0.0" << ","
                            << accessibility.second << ","
                            << accessibility.first
                            << '\n';
                    }
                };

                // シードごとに生成するノードを統一
                std::vector<Node_2> nodes = Net_2::generate_random_nodes_for_external_use(rDn_size, domain, rng);
                
                // パラメータセットごとに最適化
                #pragma omp parallel for schedule(dynamic)
                for (int p_i = 0; p_i < static_cast<int>(parameter_sets.size()); ++p_i) {
                    const auto& param_set = parameter_sets.at(p_i);
                    size_t facility_num;
                    size_t sign_num;
                    double facility_visible_range;
                    double sign_visible_range;
                    double anchor_visible_range;
                    size_t trial;
                    std::tie(
                        facility_num,
                        sign_num,
                        facility_visible_range,
                        sign_visible_range,
                        anchor_visible_range,
                        trial
                    ) = param_set;

                    const size_t current_solution_id = seed * 1000000 + static_cast<size_t>(p_i) + 1;

                    // スレッドローカル乱数エンジンのシードを試行ごとに分離
                    Random_Engine::set_seed(static_cast<unsigned int>(solution_id));

                    // 実行済みならスキップ
                    std::string current_distribution_file = output_data_folder +
                                                            "distribution_" +
                                                            std::to_string(seed) +
                                                            "_" +
                                                            std::to_string(facility_num) +
                                                            "_" +
                                                            std::to_string(facility_visible_range) +
                                                            "_" +
                                                            std::to_string(sign_num) +
                                                            "_" +
                                                            std::to_string(sign_visible_range) +
                                                            "_" +
                                                            std::to_string(anchor_visible_range) +
                                                            "_" +
                                                            std::to_string(trial) +
                                                            ".csv";

                    if (std::filesystem::exists(current_distribution_file)) {
                        #pragma omp critical
                        std::cout << "Skipping facility_num=" << facility_num
                                  << ", facility_visible_range=" << facility_visible_range
                                  << ", sign_num=" << sign_num
                                  << ", sign_visible_range=" << sign_visible_range
                                  << ", anchor_visible_range=" << anchor_visible_range
                                  << ", trial=" << trial
                                  << " for seed " << seed
                                  << " (already exists: " << current_distribution_file << ")" << std::endl;
                        continue;
                    }

                    // ランダムドロネー網の生成
                    auto start_rDnGen = std::chrono::high_resolution_clock::now();
                    
                    rDn_2 rdn(rDn_size, domain);
                    rdn.initialize(nodes);  // あらかじめ生成しておいたノードを使う
                    rdn.disconnect_edges(obstacles);
                    std::shared_ptr<Net_2> rdn_trial_ptr = std::make_shared<rDn_2>(rdn);

                    auto end_rDnGen = std::chrono::high_resolution_clock::now();
                    auto runtime_rDnGen = std::chrono::duration_cast<std::chrono::milliseconds>(end_rDnGen - start_rDnGen).count();
                    std::cout << "Random Delaunay network generation time: " << runtime_rDnGen << " ms" << std::endl;
                    
                    // 平均エッジ長の計算
                    double total_edge_length = 0.0;
                    Net_2::edge_iterator eit, eit_end;
                    for (boost::tie(eit, eit_end) = boost::edges(*rdn_trial_ptr); eit != eit_end; ++eit) {
                        auto src = boost::source(*eit, *rdn_trial_ptr);
                        auto tgt = boost::target(*eit, *rdn_trial_ptr);
                        auto src_p = (*rdn_trial_ptr)[src];
                        auto tgt_p = (*rdn_trial_ptr)[tgt];
                        double edge_length = std::sqrt(
                            std::pow(src_p->x() - tgt_p->x(), 2) + 
                            std::pow(src_p->y() - tgt_p->y(), 2)
                        );
                        total_edge_length += edge_length;
                    }
                    double num_edges = boost::num_edges(*rdn_trial_ptr);
                    double avg_edge_length = (num_edges > 0) ? total_edge_length / num_edges : 0.0;

                    std::cout << "processing facility_num=" << facility_num
                              << ", facility_visible_range=" << facility_visible_range
                              << ", sign_num=" << sign_num
                              << ", sign_visible_range=" << sign_visible_range
                              << ", anchor_visible_range=" << anchor_visible_range
                              << ", trial=" << trial
                              << " for seed " << seed
                              << " (avg_edge_length=" << avg_edge_length << ")" 
                              << std::endl;

                    // ソルバの設定
                    Net_SGFLP net_sgflp(rdn_trial_ptr);
                    net_sgflp.set_facility_visible_length(facility_visible_range);
                    net_sgflp.set_sign_visible_length(sign_visible_range);
                    net_sgflp.set_anchor_visible_length(anchor_visible_range);
                    net_sgflp.set_demands(inner_point);
                    net_sgflp.initialize_anchors(anchors); // 拠点は不変なので先に初期化
                    net_sgflp.initialize_facilities(facility_num);
                    net_sgflp.initialize_signs(sign_num);
                    net_sgflp.initialize_trees();
                    net_sgflp.initialize_assignments();

                    Facilities_Signs_Pair initial_solution = std::make_pair(net_sgflp.get_facilities(), net_sgflp.get_signs());
                    std::shared_ptr<SGFLP_SA> solver_ptr = std::make_shared<SGFLP_SA>(net_sgflp, 0.1, 0.33);

                    Simulated_Annealing<std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>> sa(
                        init_temperature,
                        cooling_rate,
                        max_iter,
                        [solver_ptr, optim_mode](const std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> solution){
                            return solver_ptr->evaluate_function(solution, optim_mode);
                        },
                        [solver_ptr](const std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>& current_solution){
                            return solver_ptr->generate_neighbor_function_with_jump(current_solution);
                        }
                    );

                    // 求解
                    std::string log_file_name = log_data_folder + "log_fslp_" + std::to_string(current_solution_id) + ".cout";
                    std::ofstream log_file(log_file_name);

                    auto start = std::chrono::high_resolution_clock::now();
                    Facilities_Signs_Pair best_solution;
                    if (facility_num == 0 && sign_num == 0) {
                        // サービス供給点、サインがない場合、解の改善のしようがない
                        best_solution = initial_solution;
                    } else {
                        best_solution = sa.solve(initial_solution, show_progress, logging, &log_file);
                    }
                    
                    auto end = std::chrono::high_resolution_clock::now();

                    // 結果の記録
                    double cost = solver_ptr->evaluate_function(best_solution, optim_mode);
                    auto runtime = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();

                    #pragma omp critical(case19_io)
                    {
                        parameter_table
                            << init_temperature << ","
                            << cooling_rate << ","
                            << max_iter << ","
                            << optim_mode << ","
                            << rDn_size << ","
                            << current_solution_id << ","
                            << seed << ","
                            << trial << ","
                            << facility_num << ","
                            << facility_visible_range << ","
                            << sign_num << ","
                            << sign_visible_range << ","
                            << anchor_visible_range
                            << std::endl;
                        parameter_table.flush();

                        result_table
                            << current_solution_id << ","
                            << seed << ","
                            << trial << ","
                            << cost << ","
                            << runtime
                            << std::endl;
                        result_table.flush();

                        write_nodes(solution_table, solver_ptr, current_solution_id, seed, trial, "facility", best_solution.first);
                        write_nodes(solution_table, solver_ptr, current_solution_id, seed, trial, "sign", best_solution.second);
                        write_nodes(solution_table, solver_ptr, current_solution_id, seed, trial, "anchor", solver_ptr->net_sgflp.get_anchors());
                    }

                    std::ofstream distribution_table(output_data_folder +
                                                     "distribution_" +
                                                     std::to_string(seed) +
                                                     "_" +
                                                     std::to_string(facility_num) +
                                                     "_" +
                                                     std::to_string(facility_visible_range) +
                                                     "_" +
                                                     std::to_string(sign_num) +
                                                     "_" +
                                                     std::to_string(sign_visible_range) +
                                                     "_" +
                                                     std::to_string(anchor_visible_range) +
                                                     "_" +
                                                     std::to_string(trial) +
                                                     ".csv");
                    write_distribution(distribution_table, solver_ptr, current_solution_id, seed, trial);

                    // 設定をもとに戻す
                    net_sgflp.clear();

                    // 進行状況
                    size_t done;

                    #pragma omp atomic capture
                    done = ++finished_tasks;

                    auto now = std::chrono::steady_clock::now();
                    double elapsed =
                        std::chrono::duration<double>(now - global_start).count();

                    double rate = done / elapsed;
                    double remaining = (total_tasks - done) / rate;

                    #pragma omp critical
                    {
                    std::cout << "\rProgress "
                              << done << "/" << total_tasks
                              << " | ETA "
                              << remaining/60 << " min"
                              << std::flush;
                    }
                }

            }

            break;
        }
        case 21: {
            //** eCAADe Presentation **//
            typedef std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> Facilities_Signs_Pair;

            //* データフォルダの入力
            std::string data_folder_path;
            std::cout << "Enter the data folder path: ";
            std::cin >> data_folder_path;

            //* 入力情報の読み込み
            Polygon_2 domain;                                           // 対象領域
            std::vector<std::shared_ptr<Obstacle_2>> buildings;         // 建物（通過不可、不可視）
            std::vector<std::shared_ptr<Obstacle_2>> barriers;          // 障壁（通過不可、可視）
            std::vector<std::shared_ptr<Obstacle_2>> domain_segments;   // 対象領域の外形線
            std::vector<Point_2> base_points;                           // ベースポイント
            Point_2 inner_point;                                        // 対象領域内部にある点
            std::vector<Point_2> default_AED_points;                    // 現状のAEDの座標

            std::string input_data_folder = data_folder_path + "/input/";
            std::string domain_f_path = input_data_folder + "domain.cin";
            std::string buildings_f_path = input_data_folder + "buildings.cin";
            std::string barriers_f_path = input_data_folder + "barriers.cin";
            std::string basepoints_f_path = input_data_folder + "basepoints.cin";
            std::string inner_point_f_path = input_data_folder + "inner_point.cin";
            std::string default_AED_points_f_path = input_data_folder + "default_AED_points.cin";

            // 対象領域
            domain = Net_2::read_domain(domain_f_path);
            
            // 障害物
            buildings = Obstacle_2::read_obstacles(buildings_f_path);
            barriers = Obstacle_2::read_obstacles(barriers_f_path);
            domain_segments = Obstacle_2::convert_polygon(domain, 
                                            false, 
                                            false, 
                                            true, 
                                            Obstacle_2::DOMAIN_NAME);

            std::vector<std::shared_ptr<Obstacle_2>> obstacles;
            obstacles.insert(obstacles.end(), buildings.begin(), buildings.end());
            obstacles.insert(obstacles.end(), barriers.begin(), barriers.end());
            obstacles.insert(obstacles.end(), domain_segments.begin(), domain_segments.end());

            // ベースポイント
            std::ifstream basepoints_file(basepoints_f_path);

            if (!basepoints_file.is_open()) {
                std::cerr << "Could not open the basepoints file!" << std::endl;
            }

            std::string bline;
            double bx;
            double by;
            while (std::getline(basepoints_file, bline)) {
                std::istringstream bline_stream(bline);
                bline_stream >> bx >> by;
                base_points.emplace_back(bx, by);
            }
            basepoints_file.close();

            // 内部点
            std::ifstream inner_point_file(inner_point_f_path);
            double x, y;
            inner_point_file >> x >> y;
            inner_point = Point_2(x, y);
            inner_point_file.close();

            // 現状のAEDの座標
            std::ifstream default_AED_points_file(default_AED_points_f_path);

            if (!default_AED_points_file.is_open()) {
                std::cerr << "Could not open the default AED points file!" << std::endl;
            } 

            std::string aline;
            double ax;
            double ay;
            while (std::getline(default_AED_points_file, aline)) {
                std::istringstream aline_stream(aline);
                aline_stream >> ax >> ay;
                default_AED_points.emplace_back(ax, ay);
            }
            default_AED_points_file.close();

            //* 焼きなまし法のハイパーパラメータの設定
            double init_temperature = 1.0e7;     // 初期温度
            double cooling_rate = 0.999;          // 冷却率
            double max_iter = 1000;               // 最大反復回数

            //* 試行するパラメータセット
            size_t optim_mode = FSLP_SA::MODE_MINSUM;
            size_t rDn_size = 50000;
            size_t seed = 17;
            size_t AED_num = 5;  // AEDの数
            double visible_range = 20000.0;
            size_t trial = 0;

            size_t solution_id = seed * 1000000 + trial + 1;
            auto global_start = std::chrono::steady_clock::now();

            //* 実行
            Random_Engine::set_seed(seed);
            auto& rng = Random_Engine::get_engine();

            //* 出力の設定
            bool show_progress = true;
            bool logging = true;

            std::string log_data_folder = data_folder_path + "/log/";
            std::string output_data_folder = data_folder_path + "/output/";

            std::filesystem::create_directories(log_data_folder);
            std::filesystem::create_directories(output_data_folder);

            std::string seed_tag = "seed_" + std::to_string(seed);
            std::ofstream parameter_table(output_data_folder + "parameters_" + seed_tag + ".csv");
            std::ofstream result_table(output_data_folder + "experiment_results_" + seed_tag + ".csv");
            std::ofstream solution_table(output_data_folder + "solutions_" + seed_tag + ".csv");

            parameter_table
                << "init_temperature,"
                << "cooling_rate,"
                << "max_iter,"
                << "mode,"
                << "rDn_size,"
                << "solution_id,"
                << "seed,"
                << "trial,"
                << "#facility,"
                << "vis_range_facility,"
                << "#sign,"
                << "vis_range_sign,"
                << std::endl;

            result_table
                << "solution_id,"
                << "seed,"
                << "trial,"
                << "cost,"
                << "runtime"
                << std::endl;

            solution_table
                << "solution_id,"
                << "seed,"
                << "trial,"
                << "type,"
                << "node_id,"
                << "x,"
                << "y,"
                << "z"
                << std::endl;

            auto write_nodes = [](
                std::ofstream& solution_table,
                const std::shared_ptr<FSLP_SA> solver_ptr, 
                const size_t solution_id,
                                const size_t seed, 
                                const int trial, 
                                const std::string& type, 
                const auto& container) 
            {
                for (const auto& id : container) {

                    Node_2 node = *((*(solver_ptr->net_fslp.net_ptr))[id]);

                    solution_table
                        << solution_id << ","
                        << seed << ","
                        << trial << ","
                        << type << ","
                        << id << ","
                        << node.x() << ","
                        << node.y() << ","
                        << "0.0"
                        << std::endl;
                }
            };

            // distribution table の書き出し関数
            auto write_distribution = [&](
                std::ofstream& distribution_table,
                const std::shared_ptr<FSLP_SA> solver_ptr, 
                const size_t solution_id,
                const size_t seed, 
                const int trial) 
            {
                distribution_table
                    << "solution_id,"
                    << "seed,"
                    << "trial,"
                    << "node_id,"
                    << "x,"
                    << "y,"
                    << "z,"
                    << "accessibility"
                    << "pattern"
                    << std::endl;

                for (const auto& demand : solver_ptr->net_fslp.get_demands()) {
                    std::pair<size_t, double> accessibility = solver_ptr->net_fslp.calculate_cost(demand);

                    distribution_table
                        << solution_id << ","
                        << seed << ","
                        << trial << ","
                        << demand << ","
                        << (*solver_ptr->net_fslp.net_ptr)[demand]->x() << ","
                        << (*solver_ptr->net_fslp.net_ptr)[demand]->y() << ","
                        << "0.0" << ","
                        << accessibility.second << ","
                        << accessibility.first
                        << '\n';
                }
            };


            // ランダムドロネー網の設定
            rDn_2 rdn(rDn_size, domain);
            rdn.initialize(rng);
            rdn.disconnect_edges(obstacles);
            std::shared_ptr<Net_2> rdn_ptr = std::make_shared<rDn_2>(rdn);

            std::ofstream rdn_node_table(output_data_folder + "rdn_nodes_" + seed_tag + ".csv");
            rdn_node_table
                << "node_id,"
                << "x,"
                << "y,"
                << "z"
                << std::endl;
            rdn_node_table << std::scientific
                           << std::setprecision(std::numeric_limits<double>::max_digits10);
            for (const auto& node_id : boost::make_iterator_range(boost::vertices(*rdn_ptr))) {
                rdn_node_table
                    << node_id << ","
                    << (*rdn_ptr)[node_id]->x() << ","
                    << (*rdn_ptr)[node_id]->y() << ","
                    << "0.0"
                    << std::endl;
            }

            // 平均エッジ長の計算
            double total_edge_length = 0.0;
            Net_2::edge_iterator eit, eit_end;
            for (boost::tie(eit, eit_end) = boost::edges(*rdn_ptr); eit != eit_end; ++eit) {
                auto src = boost::source(*eit, *rdn_ptr);
                auto tgt = boost::target(*eit, *rdn_ptr);
                auto src_p = (*rdn_ptr)[src];
                auto tgt_p = (*rdn_ptr)[tgt];
                double edge_length = std::sqrt(
                    std::pow(src_p->x() - tgt_p->x(), 2) + 
                    std::pow(src_p->y() - tgt_p->y(), 2)
                );
                total_edge_length += edge_length;
            }
            double num_edges = boost::num_edges(*rdn_ptr);
            double avg_edge_length = (num_edges > 0) ? total_edge_length / num_edges : 0.0;

            // 最適化
            {
                            
                // 実行済みならスキップ
                std::string current_distribution_file = output_data_folder + 
                                                "distribution_" + 
                                                std::to_string(seed) + 
                                                "_" +
                                                std::to_string(AED_num) + 
                                                "_" +
                                                std::to_string(visible_range) +
                                                "_" +
                                                std::to_string(trial) + 
                                                ".csv";
                
                if (std::filesystem::exists(current_distribution_file)) {
                    std::cout << "Skipping AED_num=" << AED_num 
                                << ", visible_range=" << visible_range 
                                << ", trial=" << trial 
                                << " for seed " << seed 
                                << " (already exists: " << current_distribution_file << ")" << std::endl;
                    return EXIT_SUCCESS;
                }
                
                // ソルバの設定                      
                Net_FSLP net_fslp(rdn_ptr);
                net_fslp.set_visible_length(visible_range);
                net_fslp.set_demands(inner_point);
                net_fslp.initialize_facilities(AED_num);
                net_fslp.initialize_signs(0);
                net_fslp.initialize_anchors(base_points);

                Facilities_Signs_Pair initial_solution = std::make_pair(net_fslp.get_facilities(), net_fslp.get_signs());

                std::shared_ptr<FSLP_SA> solver_ptr = std::make_shared<FSLP_SA>(net_fslp);

                Simulated_Annealing<std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>> sa(
                    init_temperature,    
                    cooling_rate,      
                    max_iter,       
                    [solver_ptr, optim_mode](const std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>> solution){
                        return solver_ptr->evaluate_function(solution, optim_mode);
                    }, 
                    [solver_ptr](const std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>& current_solution){
                        return solver_ptr->generate_neighbor_function_with_jump(current_solution);
                    }
                );

                // 求解
                std::string log_file_name = log_data_folder + "log_fslp_" + std::to_string(solution_id) + ".cout";
                std::ofstream log_file(log_file_name);

                auto start = std::chrono::high_resolution_clock::now();
                Facilities_Signs_Pair best_solution = sa.solve(initial_solution, show_progress, logging, &log_file);
                auto end = std::chrono::high_resolution_clock::now();

                // 結果の記録
                double cost = solver_ptr->evaluate_function(best_solution, optim_mode);
                auto runtime = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();

                parameter_table
                    << init_temperature << ","
                    << cooling_rate << ","
                    << max_iter << ","
                    << optim_mode << ","
                    << rDn_size << ","
                    << solution_id << ","
                    << seed << ","
                    << trial << ","
                    << AED_num << ","
                    << visible_range << ","
                    << 0 << ","
                    << visible_range << ","
                    << std::endl;
                parameter_table.flush();

                result_table
                    << solution_id << ","
                    << seed << ","
                    << trial << ","
                    << cost << ","
                    << runtime
                    << std::endl;
                result_table.flush();

                write_nodes(solution_table, solver_ptr, solution_id, seed, trial, "facility", best_solution.first);
                write_nodes(solution_table, solver_ptr, solution_id, seed, trial, "sign", best_solution.second);
                write_nodes(solution_table, solver_ptr, solution_id, seed, trial, "anchor", solver_ptr->net_fslp.get_anchors());

                std::ofstream distribution_table(output_data_folder + 
                                                "distribution_" + 
                                                std::to_string(seed) + 
                                                "_" +
                                                std::to_string(AED_num) + 
                                                "_" +
                                                std::to_string(visible_range) +
                                                "_" +
                                                std::to_string(trial) + 
                                                ".csv");
                write_distribution(distribution_table, solver_ptr, solution_id, seed, trial);

                // 設定をもとに戻す
                net_fslp.clear();

            }

            break;
        }

        case 22: {
            //** 段階的にサインを増やすSGFLP実験の準備 **//
            if (argc > 3) {
                std::cerr << "Usage: " << argv[0] << " 22 [resume_run_folder]" << std::endl;
                return 1;
            }

            //* データフォルダの入力
            std::string data_folder_path;
            std::cout << "Enter the data folder path: ";
            if (!(std::cin >> data_folder_path)) return 1;

            //* 並列数
            std::cout << "Enter the number of threads: ";
            int thread_num;
            if (!(std::cin >> thread_num)) return 1;
            if (thread_num <= 0 || thread_num > omp_get_max_threads()) {
                std::cerr << "Invalid number of threads. Using maximum available threads: " << omp_get_max_threads() << std::endl;
                thread_num = omp_get_max_threads();
            }
            omp_set_num_threads(thread_num);

            //* どのエンティティも不可視のときのコスト計算方法
            std::string anchor_cost_mode;
            do {
                std::cout << "Select uncovered-demand anchor cost (best/average): ";
                if (!(std::cin >> anchor_cost_mode)) return 1;
                if (anchor_cost_mode != "best" && anchor_cost_mode != "average") {
                    std::cerr << "Invalid option. Enter 'best' or 'average'." << std::endl;
                }
            } while (anchor_cost_mode != "best" && anchor_cost_mode != "average");
            const bool knowing_closest_anchor = anchor_cost_mode == "best";

            //* 需要点のサンプリング方法の選択
            std::string sampling_policy_name;
            do {
                std::cout << "Select demand sampling policy (fixed/resampled): ";
                if (!(std::cin >> sampling_policy_name)) {
                    return 1;
                }
                if (sampling_policy_name != "fixed" && sampling_policy_name != "resampled") {
                    std::cerr << "Invalid option. Enter 'fixed' or 'resampled'." << std::endl;
                }
            } while (sampling_policy_name != "fixed" && sampling_policy_name != "resampled");
            const auto sampling_policy = sampling_policy_name == "fixed"
                ? SGFLP_SA::Sampling_Policy::Fixed
                : SGFLP_SA::Sampling_Policy::Resampled;

            //* 入力ファイルを確認してから、ネットワーク生成に進む。
            const std::string input_data_folder = data_folder_path + "/input/";
            for (const auto* filename : {"domain.cin", "walls.cin", "barriers.cin", "anchors.cin", "inner_point.cin"}) {
                std::ifstream input(input_data_folder + filename);
                if (!input) {
                    std::cerr << "Could not open input file: " << input_data_folder + filename << std::endl;
                    return 1;
                }
            }

            //* 入力データの読み込み
            const Polygon_2 domain = Net_2::read_domain(input_data_folder + "domain.cin");
            auto obstacles = Obstacle_2::read_obstacles(input_data_folder + "walls.cin");
            const auto barriers = Obstacle_2::read_obstacles(input_data_folder + "barriers.cin");
            const auto domain_segments = Obstacle_2::convert_polygon(
                domain, false, false, true, Obstacle_2::DOMAIN_NAME);
            obstacles.insert(obstacles.end(), barriers.begin(), barriers.end());
            obstacles.insert(obstacles.end(), domain_segments.begin(), domain_segments.end());

            std::vector<Point_2> anchors;
            std::ifstream anchors_file(input_data_folder + "anchors.cin");
            std::string line;
            while (std::getline(anchors_file, line)) {
                if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
                std::istringstream coordinates(line);
                double anchor_x, anchor_y;
                if (!(coordinates >> anchor_x >> anchor_y)) {
                    std::cerr << "Invalid anchor coordinates: " << line << std::endl;
                    return 1;
                }
                anchors.emplace_back(anchor_x, anchor_y);
            }
            if (!anchors_file.eof() || anchors.empty()) {
                std::cerr << "Could not read anchors or no anchors were provided." << std::endl;
                return 1;
            }

            std::ifstream inner_point_file(input_data_folder + "inner_point.cin");
            double inner_x, inner_y;
            if (!(inner_point_file >> inner_x >> inner_y)) {
                std::cerr << "Invalid inner point coordinates." << std::endl;
                return 1;
            }
            const Point_2 inner_point(inner_x, inner_y);

            //* case 19と同じ条件を、サイン数の少ない段階から順に並べる。
            const size_t rDn_size = 200000;
            const size_t rdn_seed = 17;
            const size_t trial_num = 9;
            const size_t randomized_initialization_candidate_count = 10; //TODO 候補数を増やしたほうが良いか検討
            const std::vector<size_t> facility_nums = {0, 2, 4, 8};
            const std::vector<size_t> sign_nums = {0, 3, 6, 12};
            const std::vector<double> facility_visible_ranges = {0.0, 15000.0, 30000.0, 60000.0};
            const std::vector<double> sign_visible_ranges = {15000.0, 30000.0, 60000.0};
            const std::vector<double> anchor_visible_ranges = {100000.0};

            if (
                trial_num == 0 || randomized_initialization_candidate_count == 0 || sign_nums.empty() || sign_nums.front() != 0 ||
                std::adjacent_find(sign_nums.begin(), sign_nums.end(),
                    [](size_t previous, size_t next) { return previous >= next; }) != sign_nums.end()
            ) {
                std::cerr << "Use positive trial_num and randomized_initialization_candidate_count, and strictly increasing sign_nums starting at zero." << std::endl;
                return 1;
            }

            /*************************************************
             * @brief 初期解の種類を表す列挙型
             * @enum Initialization
             * @var Initialization::Random ランダムに初期解を生成する
             * @var Initialization::ZeroSigns サインをすべてゼロに設定する
             * @var Initialization::PreviousStage 前段階の解を初期解として使用する
             * 
             *************************************************/
            enum class Initialization { Random, ZeroSigns, PreviousStage };
            const auto initialization_name = [](Initialization initialization) {
                switch (initialization) {
                    case Initialization::Random: return "random";
                    case Initialization::ZeroSigns: return "zero_signs";
                    case Initialization::PreviousStage: return "previous_stage";
                }
                return "unknown";
            };

            //* パラメータセットの格納
            // 施設数、サイン数、施設可視距離、サイン可視距離、拠点可視距離、試行回数、初期解の種類
            std::vector<std::tuple<size_t, size_t, double, double, double, size_t, Initialization>> parameter_sets;
            // 初期解ごとの試行回数は
            // パラメータセットごとの試行回数が、たとえば、7のときは
            // ランダム：3、サインなしからの継承：2、前段階からの継承：2
            const size_t inheritance_trials = trial_num / 3;
            const size_t random_trials = trial_num - 2 * inheritance_trials;
            parameter_sets.reserve(
                facility_nums.size() * sign_nums.size() * facility_visible_ranges.size() *
                sign_visible_ranges.size() * anchor_visible_ranges.size() * trial_num
            );

            // サイン数を最外周に置き、前段階の全条件が次段階より先に並ぶようにする。
            for (size_t sign_num_stage = 0; sign_num_stage < sign_nums.size(); ++sign_num_stage) {
                const auto sign_num = sign_nums.at(sign_num_stage);
                for (const auto facility_num : facility_nums) {
                    const std::vector<double> facility_visible_candidates =
                        facility_num == 0 ? std::vector<double>{-1.0} : facility_visible_ranges;
                    const std::vector<double> sign_visible_candidates =
                        sign_num == 0 ? std::vector<double>{-1.0} : sign_visible_ranges;

                    for (const auto facility_visible_range : facility_visible_candidates) {
                        for (const auto sign_visible_range : sign_visible_candidates) {
                            for (const auto anchor_visible_range : anchor_visible_ranges) {
                                for (size_t trial = 0; trial < trial_num; ++trial) {
                                    auto initialization = Initialization::Random;
                                    if (
                                        trial >= random_trials &&                       // ランダムが終わっている
                                        trial < random_trials + inheritance_trials &&   // ランダムとサイン0からの継承が終わっていない
                                        sign_num_stage > 0                              // サインが0でない
                                    ) {
                                        initialization = Initialization::ZeroSigns;
                                    } else if (
                                        trial >= random_trials + inheritance_trials &&  // ランダムとサイン0からの継承が終わっている
                                        sign_num_stage > 1                              // サイン0からの継承と事前継承が異なる
                                    ) {
                                        initialization = Initialization::PreviousStage;
                                    }
                                    parameter_sets.emplace_back(
                                        facility_num, sign_num,
                                        facility_visible_range, sign_visible_range, anchor_visible_range,
                                        trial, initialization
                                    );
                                }
                            }
                        }
                    }
                }
            }

            std::cout << "Case 22 staged optimization plan (" << trial_num
                      << " trials per condition; unavailable inheritance slots use random):" << std::endl;
            for (const auto sign_num : sign_nums) {
                const auto stage_trials = std::count_if(
                    parameter_sets.begin(), parameter_sets.end(),
                    [sign_num](const auto& parameters) { return std::get<1>(parameters) == sign_num; }
                );
                std::cout << "  signs=" << sign_num << ": " << stage_trials << " trials" << std::endl;
            }
            std::cout << "Total: " << parameter_sets.size() << " trials" << std::endl;
            if (
                parameter_sets.empty() || parameter_sets.size() > static_cast<size_t>(std::numeric_limits<int>::max()) ||
                parameter_sets.size() > std::numeric_limits<unsigned int>::max() - rdn_seed * 1000000
            ) {
                std::cerr << "Invalid number of trials or search seeds." << std::endl;
                return 1;
            }

            //* 結果を格納するフォルダ
            const auto output_base = std::filesystem::path(data_folder_path) / "output" /
                anchor_cost_mode / sampling_policy_name / "case22";
            std::filesystem::path output_folder;
            std::error_code output_error;
            std::filesystem::create_directories(output_base, output_error);
            if (output_error) {
                std::cerr << "Could not create output folder: " << output_error.message() << std::endl;
                return 1;
            }

            //* 実行日時でタグづけ
            const auto run_tag = std::to_string(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count());
            for (size_t suffix = 0; ; ++suffix) {
                output_folder = output_base / ("run_" + run_tag + "_" + std::to_string(suffix));
                if (std::filesystem::create_directory(output_folder, output_error)) break;
                if (output_error) {
                    std::cerr << "Could not create run folder: " << output_error.message() << std::endl;
                    return 1;
                }
            }

            const auto log_folder = std::filesystem::path(data_folder_path) / "log" /
                anchor_cost_mode / sampling_policy_name / "case22" / output_folder.filename();
            if (!std::filesystem::create_directories(log_folder, output_error)) {
                std::cerr << "Could not create new log folder " << log_folder;
                if (output_error) std::cerr << ": " << output_error.message();
                std::cerr << std::endl;
                return 1;
            }

            //* 出力ファイルの作成
            std::ofstream parameter_table(output_folder / "parameters.csv");
            std::ofstream result_table(output_folder / "experiment_results.csv");
            if (!parameter_table || !result_table) {
                std::cerr << "Could not open result tables in " << output_folder << std::endl;
                return 1;
            }
            try {
                for (auto* table : {&parameter_table, &result_table}) {
                    table->exceptions(std::ios::failbit | std::ios::badbit);
                    *table << std::scientific << std::setprecision(std::numeric_limits<double>::max_digits10);
                }
                parameter_table << 
                    "solution_id,init_temperature,cooling_rate,max_iter,min_iter,max_no_improvement,"
                    "mode,rDn_size,seed,trial,#facility,vis_range_facility,#sign,vis_range_sign,vis_range_anchor,"
                    "parameter_index,search_seed,initialization,parent_solution_id,anchor_cost_mode,sampling_policy,"
                    "jump_rate,sampling_rate,trial_num,thread_num,randomized_initialization_candidate_count\n";
                result_table << 
                    "solution_id,seed,trial,cost,runtime,initial_cost,parent_cost\n";
                for (auto* table : {&parameter_table, &result_table}) {
                    table->flush();
                }
            } catch (const std::exception& error) {
                std::cerr << "Could not initialize result tables: " << error.what() << std::endl;
                return 1;
            }
            std::cout << "Case 22 output folder: " << output_folder.string() << std::endl;
            std::cout << "Case 22 log folder: " << log_folder.string() << std::endl;

            //* 各スレッドで同じseedのランダムドロネー網を生成し、後続の全試行で再利用する。
            std::vector<std::shared_ptr<Net_2>> rdn_ptrs(static_cast<size_t>(thread_num));
            std::vector<std::string> network_errors(static_cast<size_t>(thread_num));
            std::vector<std::map<double, std::vector<Net_2::vertex_descriptor>>>
                facility_candidates(static_cast<size_t>(thread_num)); // 施設の初期位置の候補
            #pragma omp parallel for schedule(static)
            for (int thread_id = 0; thread_id < thread_num; ++thread_id) {
                // OpenMPの並列領域外へ例外を投げず、生成失敗は全スレッド終了後に報告する。
                try {
                    Random_Engine::set_seed(rdn_seed);
                    auto& rng = Random_Engine::get_engine();
                    rDn_2 rdn(rDn_size, domain);
                    rdn.initialize(rng);
                    rdn.disconnect_edges(obstacles);
                    auto network = std::make_shared<rDn_2>(rdn);
                    
                    // 施設の初期位置の候補を生成
                    Net_SGFLP anchor_visibility(network);
                    anchor_visibility.set_demands(inner_point);
                    anchor_visibility.set_anchor_visible_length(
                        *std::max_element(anchor_visible_ranges.begin(), anchor_visible_ranges.end()));
                    anchor_visibility.initialize_anchors(anchors);
                    anchor_visibility.initialize_facilities(0);
                    anchor_visibility.initialize_signs(0);
                    anchor_visibility.initialize_trees();
                    anchor_visibility.initialize_assignments();
                    const auto assigned_anchors = anchor_visibility.get_anchor_assignment_to_demand();
                    const auto anchor_vertices = anchor_visibility.get_anchors();
                    const auto demands = anchor_visibility.get_demands();
                    for (const auto range : anchor_visible_ranges) {
                        auto& candidates = facility_candidates.at(static_cast<size_t>(thread_id))[range];
                        for (const auto demand : demands) {
                            if (std::find(anchor_vertices.begin(), anchor_vertices.end(), demand) != anchor_vertices.end()) {
                                continue;
                            }
                            if (
                                assigned_anchors.find(demand) == assigned_anchors.end() ||
                                anchor_visibility.calculate_cost(demand).second > range
                            ) {
                                candidates.push_back(demand);
                            }
                        }
                    }
                    anchor_visibility.clear();

                    // スレッドごとのランダムドロネー網を登録
                    rdn_ptrs.at(static_cast<size_t>(thread_id)) = std::move(network);
                } catch (const std::exception& error) {
                    network_errors.at(static_cast<size_t>(thread_id)) = error.what();
                } catch (...) {
                    network_errors.at(static_cast<size_t>(thread_id)) = "Unknown network generation error";
                }
            }

            //* 各スレッドで生成したランダムドロネー網の確認
            for (size_t thread_id = 0; thread_id < rdn_ptrs.size(); ++thread_id) {
                const auto& network = rdn_ptrs.at(thread_id);
                if (!network) {
                    std::cerr << "Network generation failed for thread " << thread_id << ": "
                              << network_errors.at(thread_id) << std::endl;
                    return 1;
                }
                std::cout << " rDn for thread " << thread_id << " (seed=" << rdn_seed
                          << ", num_vertices=" << boost::num_vertices(*network)
                          << ", num_edges=" << boost::num_edges(*network) << ")" << std::endl;
            }

            //* 最適化の準備完了メッセージの出力
            std::cout << "Preparation complete: anchor_cost=" << anchor_cost_mode
                      << ", sampling_policy=" << sampling_policy_name
                      << ", anchors=" << anchors.size() << ", inner_point=" << inner_point << std::endl;

            //* ハイパーパラメータの設定
            using Facilities_Signs_Pair = std::pair<
                std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>;
            const Simulated_Annealing_Parameters sa_parameters{
                1.0e9,  // 初期温度
                0.995,  // 冷却率
                2000,   // 最大反復回数
                1000,   // 最低反復回数
                100     // 最大改善なし反復回数
            };
            const size_t optim_mode = SGFLP_SA::MODE_MINSUM;
            const double jump_rate = 0.1;
            const double sampling_rate = 0.33;
            const auto solution_id_for = [rdn_seed](size_t index) {
                return rdn_seed * 1000000 + index + 1;
            };

            //* 試行結果を保存しておくコンテナ
            // パラメータ番号をキーに結果を保持し、後続の段階から参照できるようにする。
            std::vector<Facilities_Signs_Pair> trial_solutions(parameter_sets.size());
            std::vector<double> full_costs(parameter_sets.size(), std::numeric_limits<double>::infinity());
            std::vector<std::string> trial_errors(parameter_sets.size());
            const size_t no_parent = parameter_sets.size();
            std::vector<size_t> parent_indices(parameter_sets.size(), no_parent);
            std::vector<Facilities_Signs_Pair> initial_solutions(parameter_sets.size());
            std::vector<double> initial_full_costs(parameter_sets.size(), std::numeric_limits<double>::infinity());
            std::vector<double> runtimes(parameter_sets.size());
            std::vector<size_t> trial_threads(parameter_sets.size());
            std::vector<std::vector<Net_2::vertex_descriptor>> trial_anchors(parameter_sets.size());

            /*************************************************
             * @brief チェックポイントファイルを読み込む
             * 
             *************************************************/
            const auto read_checkpoint_text = [](const std::filesystem::path& path) {
                std::ifstream input(path, std::ios::binary);
                input.exceptions(std::ios::failbit | std::ios::badbit);
                std::ostringstream contents;
                contents << input.rdbuf();
                return contents.str();
            };

            //* チェックポイントを作成する
            json checkpoint = {
                {"version", 1}, {"completed_stages", 0}, {"trials", json::array()},
                {"configuration", {
                    {"rDn_size", rDn_size}, {"seed", rdn_seed}, {"trial_num", trial_num},
                    {"thread_num", thread_num}, {"anchor_cost_mode", anchor_cost_mode},
                    {"sampling_policy", sampling_policy_name}, {"mode", optim_mode},
                    {"random_facility_initialization", "outside_anchor_visibility"},
                    {"randomized_initialization_candidate_count", randomized_initialization_candidate_count},
                    {"jump_rate", jump_rate}, {"sampling_rate", sampling_rate},
                    {"sa", {sa_parameters.initial_temperature, sa_parameters.cooling_rate,
                        sa_parameters.max_iteration, sa_parameters.min_iteration, sa_parameters.max_no_improvement}},
                    {"parameters", json::array()}, {"inputs", json::object()}
                }}
            };

            // パラメータセットをチェックポイントに登録する
            for (const auto& parameters : parameter_sets) {
                checkpoint["configuration"]["parameters"].push_back({
                    std::get<0>(parameters), std::get<1>(parameters), std::get<2>(parameters),
                    std::get<3>(parameters), std::get<4>(parameters), std::get<5>(parameters),
                    initialization_name(std::get<6>(parameters))
                });
            }

            // 入力データをチェックポイントに登録する
            try {
                for (const auto* filename : {"domain.cin", "walls.cin", "barriers.cin", "anchors.cin", "inner_point.cin"}) {
                    checkpoint["configuration"]["inputs"][filename] = read_checkpoint_text(input_data_folder + filename);
                }
            } catch (const std::exception& error) {
                std::cerr << "Could not snapshot experiment inputs: " << error.what() << std::endl;
                return 1;
            }

            /*************************************************
             * @brief チェックポイントを保存する関数
             * 
             * @details
             * この関数は、現在のチェックポイントの内容をJSON形式でファイルに保存する。
             * まず、パラメータテーブルと結果テーブルを読み込み、チェックポイントに追加する。
             * その後、一時ファイルに書き込み、正常に書き込まれたら最終的なチェックポイントファイルにリネームする。
             * これにより、保存中にエラーが発生しても既存のチェックポイントが破損しないようにする。
             * 
             *************************************************/
            const auto save_checkpoint = [&]() {
                checkpoint["parameter_table"] = read_checkpoint_text(output_folder / "parameters.csv");
                checkpoint["result_table"] = read_checkpoint_text(output_folder / "experiment_results.csv");
                std::ofstream checkpoint_file(output_folder / "checkpoint.json.tmp");
                checkpoint_file.exceptions(std::ios::failbit | std::ios::badbit);
                checkpoint_file << checkpoint.dump() << '\n';
                checkpoint_file.close();
                std::filesystem::rename(output_folder / "checkpoint.json.tmp", output_folder / "checkpoint.json");
            };

            //* チェックポイントからの再開処理を行う
            size_t first_stage = 0;
            try {
                if (argc == 3) {
                    const auto resume_folder = std::filesystem::canonical(argv[2]);
                    auto saved_checkpoint = json::parse(read_checkpoint_text(resume_folder / "checkpoint.json"));
                    
                    // 過去のチェックポイント形式でないかを確認する
                    auto& saved_configuration = saved_checkpoint.at("configuration");
                    const bool legacy_randomized_initialization_candidate_count =
                        !saved_configuration.contains("randomized_initialization_candidate_count") &&
                        !saved_configuration.contains("initialization_candidates") &&
                        !saved_configuration.contains("sign_initialization_candidates");
                    if (saved_configuration.contains("initialization_candidates")) {
                        saved_configuration["randomized_initialization_candidate_count"] =
                            saved_configuration.at("initialization_candidates");
                        saved_configuration.erase("initialization_candidates");
                    } else if (saved_configuration.contains("sign_initialization_candidates")) {
                        saved_configuration["randomized_initialization_candidate_count"] =
                            saved_configuration.at("sign_initialization_candidates");
                        saved_configuration.erase("sign_initialization_candidates");
                    } else if (legacy_randomized_initialization_candidate_count) {
                        saved_configuration["randomized_initialization_candidate_count"] = 1;
                    }
                    
                    if (saved_checkpoint.at("version") != 1 ||
                        saved_checkpoint.at("configuration") != checkpoint.at("configuration")) {
                        throw std::runtime_error("Checkpoint version, inputs or experiment conditions do not match");
                    }
                    
                    first_stage = saved_checkpoint.at("completed_stages").get<size_t>();
                    
                    if (first_stage > sign_nums.size() || !saved_checkpoint.at("trials").is_array()) {
                        throw std::runtime_error("Invalid completed stages in checkpoint");
                    }
                    
                    // 完了しているステージの次にあたる試行回数から再開する
                    const size_t saved_trial_count = std::count_if(parameter_sets.begin(), parameter_sets.end(),
                        [&](const auto& parameters) {
                            return first_stage == sign_nums.size() || std::get<1>(parameters) < sign_nums.at(first_stage);
                        }
                    );
                    
                    if (saved_checkpoint.at("trials").size() != saved_trial_count) {
                        throw std::runtime_error("Checkpoint does not contain all completed stage trials");
                    }
                    
                    //* 完了済みの試行結果を読み込む
                    const auto source_logs = std::filesystem::path(data_folder_path) / "log" /
                        anchor_cost_mode / sampling_policy_name / "case22" / resume_folder.filename();
                    
                        for (size_t p_i = 0; p_i < saved_trial_count; ++p_i) {
                        const auto& saved = saved_checkpoint.at("trials").at(p_i);
                        if (saved.at("parameter_index").get<size_t>() != p_i) {
                            throw std::runtime_error("Invalid checkpoint trial order");
                        }
                        
                        // 結果の復元
                        trial_solutions.at(p_i) = saved.at("solution").get<Facilities_Signs_Pair>();
                        initial_solutions.at(p_i) = saved.at("initial_solution").get<Facilities_Signs_Pair>();
                        full_costs.at(p_i) = saved.at("cost").get<double>();
                        initial_full_costs.at(p_i) = saved.at("initial_cost").get<double>();
                        runtimes.at(p_i) = saved.at("runtime").get<double>();
                        parent_indices.at(p_i) = saved.at("parent_index").get<size_t>();
                        trial_threads.at(p_i) = saved.at("thread").get<size_t>();
                        trial_anchors.at(p_i) = saved.at("anchors").get<std::vector<Net_2::vertex_descriptor>>();
                        const auto& parameters = parameter_sets.at(p_i);
                        
                        // 不正な結果が保存されていないか確認
                        if (!std::isfinite(full_costs.at(p_i)) || !std::isfinite(initial_full_costs.at(p_i)) ||
                            !std::isfinite(runtimes.at(p_i)) || runtimes.at(p_i) < 0 ||
                            trial_threads.at(p_i) >= rdn_ptrs.size() ||
                            trial_solutions.at(p_i).first.size() != std::get<0>(parameters) ||
                            trial_solutions.at(p_i).second.size() != std::get<1>(parameters) ||
                            initial_solutions.at(p_i).first.size() != std::get<0>(parameters) ||
                            initial_solutions.at(p_i).second.size() != std::get<1>(parameters)) {
                            throw std::runtime_error("Invalid restored trial values or entity counts");
                        }

                        // 今回のランダムドロネー網と同じ物かを確認
                        const auto& network = rdn_ptrs.at(trial_threads.at(p_i));
                        for (const auto& coordinates : saved.at("coordinates")) {
                            const auto vertex = coordinates.at(0).get<Net_2::vertex_descriptor>();
                            if (vertex >= boost::num_vertices(*network) ||
                                coordinates.at(1).get<double>() != (*network)[vertex]->x() ||
                                coordinates.at(2).get<double>() != (*network)[vertex]->y()) {
                                throw std::runtime_error("Restored vertex coordinates differ from current network");
                            }
                        }
                        
                        // 今回のランダムドロネー網で同じ結果が得られるか検証
                        Net_SGFLP restored(network);
                        try {
                            restored.set_facility_visible_length(std::get<2>(parameters));
                            restored.set_sign_visible_length(std::get<3>(parameters));
                            restored.set_anchor_visible_length(std::get<4>(parameters));
                            restored.set_demands(inner_point);
                            restored.initialize_anchors(anchors);
                            const auto demands = restored.get_demands();
                            const auto points_for = [&](const auto& vertices) {
                                std::vector<Point_2> points;
                                for (const auto vertex : vertices) {
                                    if (std::find(demands.begin(), demands.end(), vertex) == demands.end()) {
                                        throw std::runtime_error("Restored entity is not a demand vertex");
                                    }
                                    points.emplace_back((*network)[vertex]->x(), (*network)[vertex]->y());
                                }
                                return points;
                            };
                            restored.initialize_facilities(points_for(initial_solutions.at(p_i).first));
                            restored.initialize_signs(points_for(initial_solutions.at(p_i).second));
                            points_for(trial_solutions.at(p_i).first);
                            points_for(trial_solutions.at(p_i).second);
                            if (restored.get_facilities() != initial_solutions.at(p_i).first ||
                                restored.get_signs() != initial_solutions.at(p_i).second ||
                                restored.get_anchors() != trial_anchors.at(p_i)) {
                                throw std::runtime_error("Restored layout differs from checkpoint");
                            }
                            restored.initialize_trees();
                            restored.initialize_assignments();
                            SGFLP_SA solver(restored, jump_rate, sampling_rate, knowing_closest_anchor,
                                sampling_policy, static_cast<unsigned int>(solution_id_for(p_i)));
                            const auto matches_cost = [](double actual, double expected) {
                                return std::isfinite(actual) && std::abs(actual - expected) <=
                                    1.0e-12 * std::max(1.0, std::abs(expected));
                            };
                            if (!matches_cost(solver.evaluate_function(initial_solutions.at(p_i), optim_mode, true), initial_full_costs.at(p_i)) ||
                                !matches_cost(solver.evaluate_function(trial_solutions.at(p_i), optim_mode, true), full_costs.at(p_i))) {
                                throw std::runtime_error("Restored full-demand costs differ from checkpoint");
                            }
                            restored.clear();
                        } catch (...) {
                            restored.clear();
                            throw;
                        }

                        // 対応する結果ファイルが揃っているかを確認
                        const auto id = std::to_string(solution_id_for(p_i));
                        for (const auto* prefix : {"solution_", "initial_solution_", "distribution_"}) {
                            const auto filename = std::string(prefix) + id + ".csv";
                            if (std::filesystem::file_size(resume_folder / filename) != saved.at("files").at(filename).get<uintmax_t>()) {
                                throw std::runtime_error("Missing or truncated saved trial CSV: " + filename);
                            }
                            std::filesystem::copy_file(resume_folder / filename, output_folder / filename);
                        }

                        // 対応するログが残っているかを確認
                        const auto log_name = "log_sgflp_" + id + ".cout";
                        if (std::filesystem::file_size(source_logs / log_name) != saved.at("log_size").get<uintmax_t>()) {
                            throw std::runtime_error("Missing or truncated saved SA log: " + log_name);
                        }
                        std::filesystem::copy_file(source_logs / log_name, log_folder / log_name);

                    }

                    // パラメータと結果をまとめる表が既存のものと整合するかを確認
                    for (const auto& entry : {std::make_pair("parameter_table", "parameters.csv"),
                        std::make_pair("result_table", "experiment_results.csv")}) {
                        auto text = saved_checkpoint.at(entry.first).get<std::string>();
                        const auto header = read_checkpoint_text(output_folder / entry.second);
                        
                        // レガシー形式の表をアップグレードして、サイン初期化候補列を追加
                        if (std::string(entry.first) == "parameter_table") {
                            std::istringstream legacy_table(text);
                            std::string legacy_row;
                            if (!std::getline(legacy_table, legacy_row)) {
                                throw std::runtime_error("Invalid checkpoint parameter table header");
                            }
                            if (legacy_randomized_initialization_candidate_count) {
                                if (legacy_row + ",randomized_initialization_candidate_count\n" != header ||
                                    static_cast<size_t>(std::count(text.begin(), text.end(), '\n')) != saved_trial_count + 1) {
                                    throw std::runtime_error("Invalid legacy checkpoint parameter table");
                                }
                                std::ostringstream upgraded_table;
                                upgraded_table << header;
                                while (std::getline(legacy_table, legacy_row)) {
                                    upgraded_table << legacy_row << ",1\n";
                                }
                                text = upgraded_table.str();
                            } else if (legacy_row + "\n" != header) {
                                const std::vector<std::string> old_candidate_columns = {
                                    "initialization_candidates", "sign_initialization_candidates"
                                };
                                const auto old_column = std::find_if(
                                    old_candidate_columns.begin(), old_candidate_columns.end(),
                                    [&](const auto& column) {
                                        return legacy_row.size() >= column.size() &&
                                            legacy_row.compare(legacy_row.size() - column.size(), column.size(), column) == 0;
                                    }
                                );
                                if (old_column == old_candidate_columns.end()) {
                                    throw std::runtime_error("Invalid checkpoint parameter table header");
                                }
                                legacy_row.replace(
                                    legacy_row.size() - old_column->size(), old_column->size(),
                                    "randomized_initialization_candidate_count"
                                );
                                text.replace(0, text.find('\n'), legacy_row);
                            }
                        }

                        if (text.compare(0, header.size(), header) != 0 ||
                            static_cast<size_t>(std::count(text.begin(), text.end(), '\n')) != saved_trial_count + 1) {
                            throw std::runtime_error("Invalid checkpoint summary table");
                        }
                        auto& table = std::string(entry.first) == "parameter_table" ? parameter_table : result_table;
                        table.close();
                        table.open(output_folder / entry.second);
                        table << text;
                        table.flush();
                    }
                    checkpoint = std::move(saved_checkpoint);
                    std::cout << "Resumed " << first_stage << " completed stages (" << saved_trial_count
                              << " trials) from " << resume_folder.string() << std::endl;
                }

                save_checkpoint();

            } catch (const std::exception& error) {
                std::cerr << "Could not initialize or restore checkpoint: " << error.what() << std::endl;
                return 1;
            }
            
            /*************************************************
             * @brief 表にエンティティを指定して座標を追記するラムダ関数
             * 
             *************************************************/
            const auto write_nodes = [&](std::ofstream& table, size_t index, const std::string& type, const auto& vertices) {
                const auto& network = rdn_ptrs.at(trial_threads.at(index));
                for (const auto vertex : vertices) {
                    const auto node = (*network)[vertex];
                    table << solution_id_for(index) << ',' << rdn_seed << ','
                          << std::get<5>(parameter_sets.at(index)) << ',' << type << ',' << vertex << ','
                          << node->x() << ',' << node->y() << ",0.0\n";
                }
            };

            //* 各ステージごとにパラメータセットを処理する
            for (size_t stage = first_stage; stage < sign_nums.size(); ++stage) {
                const auto sign_num = sign_nums.at(stage);
                
                //* 当該ステージのパラメータセットのインデックスを収集する
                std::vector<size_t> stage_indices;
                for (size_t p_i = 0; p_i < parameter_sets.size(); ++p_i) {
                    const auto& target = parameter_sets.at(p_i);
                    if (std::get<1>(target) != sign_num) continue;
                    stage_indices.push_back(p_i);
                    const auto initialization = std::get<6>(target);
                    if (initialization == Initialization::Random) continue;

                    // 継承元のサイン数を決定する
                    // sign_nums.front() = 0
                    const auto parent_sign_num = initialization == Initialization::ZeroSigns
                        ? sign_nums.front() : sign_nums.at(stage - 1);
                    
                    // 同条件の親候補から最良の結果を選ぶ
                    size_t parent_count = 0;
                    for (size_t candidate = 0; candidate < parameter_sets.size(); ++candidate) {
                        const auto& source = parameter_sets.at(candidate);
                        
                        if (
                            std::get<1>(source) != parent_sign_num ||                               // サイン数が継承元と異なる
                            std::get<0>(source) != std::get<0>(target) ||                           // 施設数が異なる
                            std::get<2>(source) != std::get<2>(target) ||                           // 施設の可視範囲が異なる
                            std::get<4>(source) != std::get<4>(target) ||                           // 拠点の可視範囲が異なる
                            (parent_sign_num != 0 && std::get<3>(source) != std::get<3>(target))    // サインの可視範囲が異なる
                        ) continue;
                        
                        ++parent_count;
                        const auto previous = parent_indices.at(p_i);
                        if (previous == no_parent || full_costs.at(candidate) < full_costs.at(previous)) {
                            parent_indices.at(p_i) = candidate;
                        }
                    }

                    // 親候補が適切に選ばれたかを確認
                    const auto expected_parents = trial_num;
                    if (
                        parent_count != expected_parents || parent_indices.at(p_i) == no_parent ||
                        !std::isfinite(full_costs.at(parent_indices.at(p_i)))
                    ) {
                        std::cerr << "Invalid parent trials for parameter index " << p_i << std::endl;
                        return 1;
                    }
                    
                }

                //* 当該ステージの解を探索する
                std::cout << "Starting sign=" << sign_num << " stage: " << stage_indices.size()
                          << " trials" << std::endl;
                #pragma omp parallel for schedule(dynamic)
                for (int stage_index = 0; stage_index < static_cast<int>(stage_indices.size()); ++stage_index) {
                    const auto p_i = stage_indices.at(static_cast<size_t>(stage_index));
                    const auto& parameters = parameter_sets.at(p_i);
                    const auto facility_num = std::get<0>(parameters);
                    const auto initialization = std::get<6>(parameters);
                    const auto parent_index = parent_indices.at(p_i);
                    const auto search_seed = static_cast<unsigned int>(solution_id_for(p_i));
                    const auto thread_id = static_cast<size_t>(omp_get_thread_num());
                    Net_SGFLP net_sgflp(rdn_ptrs.at(thread_id));
                    try {
                        std::ofstream log_file(log_folder / ("log_sgflp_" + std::to_string(solution_id_for(p_i)) + ".cout"));
                        log_file.exceptions(std::ios::failbit | std::ios::badbit);
                        log_file << std::scientific << std::setprecision(std::numeric_limits<double>::max_digits10);
                        log_file << "# solution_id=" << solution_id_for(p_i)
                                 << ", parameter_index=" << p_i << ", search_seed=" << search_seed
                                 << ", initialization=" << initialization_name(initialization)
                                 << ", parent_solution_id=";
                        if (parent_index != no_parent) log_file << solution_id_for(parent_index);
                        log_file << '\n' << "# anchor_cost=" << anchor_cost_mode
                                 << ", sampling_policy=" << sampling_policy_name << ", sampling_rate=" << sampling_rate
                                 << '\n' << "# iteration temperature best_sampled_cost current_sampled_cost duration_ms"
                                 << " best_solution current_solution\n";
                        Random_Engine::set_seed(search_seed);
                        net_sgflp.set_facility_visible_length(std::get<2>(parameters));
                        net_sgflp.set_sign_visible_length(std::get<3>(parameters));
                        net_sgflp.set_anchor_visible_length(std::get<4>(parameters));
                        net_sgflp.set_demands(inner_point);
                        net_sgflp.initialize_anchors(anchors);

                        std::vector<Facilities_Signs_Pair> initial_layout_candidates;
                        const auto demands = net_sgflp.get_demands();
                        const auto anchor_vertices = net_sgflp.get_anchors();
                        
                        /*************************************************
                         * @brief vertex_descriptor を Point_2 に変換するラムダ関数                         * 
                         *************************************************/
                        const auto points_for = [&](const std::vector<Net_2::vertex_descriptor>& vertices) {
                            std::vector<Point_2> points;
                            for (const auto vertex : vertices) {
                                if (std::find(demands.begin(), demands.end(), vertex) == demands.end()) {
                                    throw std::runtime_error("Entity is not a current demand vertex");
                                }
                                const auto node = (*net_sgflp.net_ptr)[vertex];
                                points.emplace_back(node->x(), node->y());
                            }
                            return points;
                        };

                        if (initialization == Initialization::Random) {
                            // 施設・サインの初期位置の候補を生成
                            const auto& candidates = facility_candidates.at(thread_id).at(std::get<4>(parameters));
                            if (facility_num > candidates.size()) {
                                throw std::runtime_error("Not enough demands outside anchor visibility to initialize facilities");
                            }

                            initial_layout_candidates.reserve(randomized_initialization_candidate_count);
                            for (size_t candidate = 0; candidate < randomized_initialization_candidate_count; ++candidate) {
                                // 施設の初期位置を生成
                                const auto facility_vertices = random_sampling(candidates, facility_num, false);
                                
                                // 施設がない場所に、サインの初期位置を生成
                                std::vector<Net_2::vertex_descriptor> available_demands;
                                for (const auto demand : demands) {
                                    if (
                                        std::find(facility_vertices.begin(), facility_vertices.end(), demand) == facility_vertices.end() &&
                                        std::find(anchor_vertices.begin(), anchor_vertices.end(), demand) == anchor_vertices.end()
                                    ) {
                                        available_demands.push_back(demand);
                                    }
                                }
                                const auto sign_vertices = random_sampling(available_demands, sign_num, false);
                                
                                // 初期解を登録
                                initial_layout_candidates.emplace_back(facility_vertices, sign_vertices);
                            }

                            // 初期解の施設・サインの位置をネットワークに反映
                            const auto& [facility_vertices, sign_vertices] = initial_layout_candidates.front();
                            net_sgflp.initialize_facilities(points_for(facility_vertices));
                            net_sgflp.initialize_signs(points_for(sign_vertices));
                            if (net_sgflp.get_facilities() != facility_vertices || net_sgflp.get_signs() != sign_vertices) {
                                throw std::runtime_error("Initialized entities differ from selected demand vertices");
                            }

                        } else {
                            const auto& parent_solution = trial_solutions.at(parent_index);
                            if (parent_solution.first.size() != facility_num || parent_solution.second.size() > sign_num) {
                                throw std::runtime_error("Invalid parent layout size");
                            }
                            // 追加するサインの置き場所候補
                            // すでにエンティティがある場所を避ける
                            std::vector<Net_2::vertex_descriptor> available_demands;
                            for (const auto demand : demands) {
                                if (
                                    std::find(parent_solution.first.begin(), parent_solution.first.end(), demand) == parent_solution.first.end() &&
                                    std::find(parent_solution.second.begin(), parent_solution.second.end(), demand) == parent_solution.second.end() &&
                                    std::find(anchor_vertices.begin(), anchor_vertices.end(), demand) == anchor_vertices.end()
                                ) {
                                    available_demands.push_back(demand);
                                }
                            }
                            
                            // 追加するサインの数を計算
                            const auto additional_count = sign_num - parent_solution.second.size();
                            if (additional_count > available_demands.size()) {
                                throw std::runtime_error("Not enough unoccupied demands to add signs");
                            }
                            
                            // 既存配置を保ち、追加するサインだけを変えた初期配置候補を生成
                            initial_layout_candidates.reserve(randomized_initialization_candidate_count);
                            for (size_t candidate = 0; candidate < randomized_initialization_candidate_count; ++candidate) {
                                auto sign_vertices = parent_solution.second;
                                const auto added_signs = random_sampling(available_demands, additional_count, false);
                                sign_vertices.insert(sign_vertices.end(), added_signs.begin(), added_signs.end());
                                initial_layout_candidates.emplace_back(parent_solution.first, std::move(sign_vertices));
                            }
                            const auto& [facility_vertices, sign_vertices] = initial_layout_candidates.front();
                            net_sgflp.initialize_facilities(points_for(facility_vertices));
                            net_sgflp.initialize_signs(points_for(sign_vertices));
                            if (net_sgflp.get_facilities() != facility_vertices || net_sgflp.get_signs() != sign_vertices) {
                                throw std::runtime_error("Restored entities differ from inherited layout");
                            }
                        }
                        
                        net_sgflp.initialize_trees();
                        net_sgflp.initialize_assignments();
                        Facilities_Signs_Pair initial_solution{
                            net_sgflp.get_facilities(), net_sgflp.get_signs()
                        };
                        SGFLP_SA solver(
                            net_sgflp, jump_rate, sampling_rate, knowing_closest_anchor,
                            sampling_policy, search_seed
                        );
                        auto initial_cost = solver.evaluate_function(initial_solution, optim_mode, true);
                        if (!std::isfinite(initial_cost)) throw std::runtime_error("Non-finite initial full-demand cost");
                        
                        // 全候補の初期配置を評価し、最もコストの低いものを選択する
                        if (!initial_layout_candidates.empty()) {
                            log_file << "# initialization_candidate=0, full_cost=" << initial_cost << '\n';
                            for (size_t candidate = 1; candidate < initial_layout_candidates.size(); ++candidate) {
                                Facilities_Signs_Pair candidate_solution{
                                    initial_layout_candidates.at(candidate).first,
                                    initial_layout_candidates.at(candidate).second
                                };
                                const auto candidate_cost = solver.evaluate_function(candidate_solution, optim_mode, true);
                                if (!std::isfinite(candidate_cost)) {
                                    throw std::runtime_error("Non-finite initialization candidate cost");
                                }
                                log_file << "# initialization_candidate=" << candidate
                                         << ", full_cost=" << candidate_cost << '\n';
                                if (candidate_cost < initial_cost) {
                                    initial_solution = std::move(candidate_solution);
                                    initial_cost = candidate_cost;
                                }
                            }
                            initial_cost = solver.evaluate_function(initial_solution, optim_mode, true);
                            if (!std::isfinite(initial_cost)) throw std::runtime_error("Non-finite selected initial cost");
                        }

                        log_file << "# initial_full_cost=" << initial_cost << '\n';
                        auto best_solution = initial_solution;
                        const auto search_start = std::chrono::steady_clock::now();
                        if (facility_num != 0 || sign_num != 0) {
                            Simulated_Annealing<Facilities_Signs_Pair> sa(
                                sa_parameters,
                                [&solver, optim_mode](const Facilities_Signs_Pair& solution) {
                                    return solver.evaluate_function(solution, optim_mode);
                                },
                                [&solver](const Facilities_Signs_Pair& solution) {
                                    return solver.generate_neighbor_function_with_jump(solution);
                                }
                            );
                            best_solution = sa.solve(initial_solution, false, true, &log_file);
                        } else {
                            log_file << "# skipped: no facilities or signs\n";
                        }
                        const auto search_end = std::chrono::steady_clock::now();
                        const auto cost = solver.evaluate_function(best_solution, optim_mode, true);
                        
                        if (!std::isfinite(cost)) throw std::runtime_error("Non-finite full-demand cost");
                        log_file << "# final_full_cost=" << cost << '\n';
                        log_file.close();

                        std::ofstream distribution_table(
                            output_folder / ("distribution_" + std::to_string(solution_id_for(p_i)) + ".csv"));
                        distribution_table.exceptions(std::ios::failbit | std::ios::badbit);
                        distribution_table << std::scientific << std::setprecision(std::numeric_limits<double>::max_digits10);
                        distribution_table << "solution_id,seed,trial,node_id,x,y,z,accessibility,pattern\n";
                        for (const auto demand : solver.net_sgflp.get_demands()) {
                            const auto accessibility = solver.net_sgflp.calculate_cost(demand, knowing_closest_anchor);
                            if (!std::isfinite(accessibility.second)) {
                                throw std::runtime_error("Non-finite demand cost in distribution");
                            }
                            const auto node = (*solver.net_sgflp.net_ptr)[demand];
                            distribution_table << solution_id_for(p_i) << ',' << rdn_seed << ','
                                << std::get<5>(parameters) << ',' << demand << ','
                                << node->x() << ',' << node->y() << ",0.0,"
                                << accessibility.second << ',' << accessibility.first << '\n';
                        }
                        distribution_table.close();
                        
                        //* 試行結果を記録する
                        trial_anchors.at(p_i) = net_sgflp.get_anchors();
                        net_sgflp.clear();
                        initial_solutions.at(p_i) = std::move(initial_solution);
                        initial_full_costs.at(p_i) = initial_cost;
                        trial_solutions.at(p_i) = std::move(best_solution);
                        full_costs.at(p_i) = cost;
                        runtimes.at(p_i) = std::chrono::duration<double, std::milli>(search_end - search_start).count();
                        trial_threads.at(p_i) = thread_id;

                        #pragma omp critical(case22_progress)
                        {
                            std::cout << "sign=" << sign_num << ", parameter_index=" << p_i
                                      << ", initialization=" << initialization_name(initialization)
                                      << ", facility_num=" << facility_num
                                      << ", facility_visible_range=" << std::get<2>(parameters)
                                      << ", sign_visible_range=" << std::get<3>(parameters)
                                      << ", anchor_visible_range=" << std::get<4>(parameters)
                                      << ", trial=" << std::get<5>(parameters) << ", search_seed=" << search_seed;
                            if (parent_index != no_parent) {
                                std::cout << ", parent_index=" << parent_index
                                          << ", parent_full_cost=" << std::setprecision(std::numeric_limits<double>::max_digits10)
                                          << full_costs.at(parent_index);
                            }
                            std::cout << ", initial_full_cost=" << std::setprecision(std::numeric_limits<double>::max_digits10)
                                      << initial_cost << ", full_cost=" << cost << std::endl;
                        }
                    } catch (const std::exception& error) {
                        net_sgflp.clear();
                        trial_errors.at(p_i) = error.what();
                    } catch (...) {
                        net_sgflp.clear();
                        trial_errors.at(p_i) = "Unknown staged trial error";
                    }
                }

                for (const auto p_i : stage_indices) {
                    if (!trial_errors.at(p_i).empty() || !std::isfinite(full_costs.at(p_i))) {
                        std::cerr << "Sign=" << sign_num << " trial failed at parameter index " << p_i << ": "
                                  << trial_errors.at(p_i) << std::endl;
                        return 1;
                    }
                }

                //* ステージが終わったらパラメータセットを表に書き込む
                try {
                    for (const auto p_i : stage_indices) {
                        const auto& parameters = parameter_sets.at(p_i);
                        const auto parent_index = parent_indices.at(p_i);
                        parameter_table << solution_id_for(p_i) << ',' << sa_parameters.initial_temperature << ','
                            << sa_parameters.cooling_rate << ',' << sa_parameters.max_iteration << ','
                            << sa_parameters.min_iteration << ',' << sa_parameters.max_no_improvement << ','
                            << optim_mode << ',' << rDn_size << ',' << rdn_seed << ',' << std::get<5>(parameters) << ','
                            << std::get<0>(parameters) << ',' << std::get<2>(parameters) << ','
                            << std::get<1>(parameters) << ',' << std::get<3>(parameters) << ','
                            << std::get<4>(parameters) << ',' << p_i << ',' << solution_id_for(p_i) << ','
                            << initialization_name(std::get<6>(parameters)) << ',';
                        if (parent_index != no_parent) parameter_table << solution_id_for(parent_index);
                        parameter_table << ',' << anchor_cost_mode << ',' << sampling_policy_name << ','
                            << jump_rate << ',' << sampling_rate << ',' << trial_num << ',' << thread_num << ','
                            << randomized_initialization_candidate_count << '\n';
                        result_table << solution_id_for(p_i) << ',' << rdn_seed << ',' << std::get<5>(parameters) << ','
                            << full_costs.at(p_i) << ',' << runtimes.at(p_i) << ',' << initial_full_costs.at(p_i) << ',';
                        if (parent_index != no_parent) result_table << full_costs.at(parent_index);
                        result_table << '\n';
                        for (const bool initial : {true, false}) {
                            const std::string prefix = initial ? "initial_solution_" : "solution_";
                            std::ofstream table(output_folder / (prefix + std::to_string(solution_id_for(p_i)) + ".csv"));
                            table.exceptions(std::ios::failbit | std::ios::badbit);
                            table << std::scientific << std::setprecision(std::numeric_limits<double>::max_digits10);
                            table << "solution_id,seed,trial,type,node_id,x,y,z\n";
                            const auto& solution = initial ? initial_solutions.at(p_i) : trial_solutions.at(p_i);
                            write_nodes(table, p_i, "facility", solution.first);
                            write_nodes(table, p_i, "sign", solution.second);
                            write_nodes(table, p_i, "anchor", trial_anchors.at(p_i));
                            table.close();
                        }
                    }
                    for (auto* table : {&parameter_table, &result_table}) {
                        table->flush();
                    }

                    // 各試行の結果をまとめてJSONに保存
                    for (const auto p_i : stage_indices) {
                        json saved = {
                            {"parameter_index", p_i}, {"solution", trial_solutions.at(p_i)},
                            {"initial_solution", initial_solutions.at(p_i)}, {"cost", full_costs.at(p_i)},
                            {"initial_cost", initial_full_costs.at(p_i)}, {"runtime", runtimes.at(p_i)},
                            {"parent_index", parent_indices.at(p_i)}, {"thread", trial_threads.at(p_i)},
                            {"anchors", trial_anchors.at(p_i)}, {"coordinates", json::array()},
                            {"files", json::object()}
                        };
                        const auto& network = rdn_ptrs.at(trial_threads.at(p_i));
                        for (const auto* vertices : {&trial_solutions.at(p_i).first, &trial_solutions.at(p_i).second,
                            &initial_solutions.at(p_i).first, &initial_solutions.at(p_i).second, &trial_anchors.at(p_i)}) {
                            for (const auto vertex : *vertices) {
                                const auto node = (*network)[vertex];
                                saved["coordinates"].push_back({vertex, node->x(), node->y()});
                            }
                        }
                        const auto id = std::to_string(solution_id_for(p_i));
                        for (const auto* prefix : {"solution_", "initial_solution_", "distribution_"}) {
                            const auto filename = std::string(prefix) + id + ".csv";
                            saved["files"][filename] = std::filesystem::file_size(output_folder / filename);
                        }
                        saved["log_size"] = std::filesystem::file_size(log_folder / ("log_sgflp_" + id + ".cout"));
                        checkpoint["trials"].push_back(std::move(saved));
                    }
                    checkpoint["completed_stages"] = stage + 1;
                    save_checkpoint();

                } catch (const std::exception& error) {
                    std::cerr << "Could not save sign=" << sign_num << " stage in " << output_folder
                              << ": " << error.what() << std::endl;
                    return 1;
                }

                std::cout << "Sign=" << sign_num << " stage complete: " << stage_indices.size()
                          << " optimized layouts saved." << std::endl;
            }

            //* フラッシュして終了する
            try {
                for (auto* table : {&parameter_table, &result_table}) {
                    table->close();
                }
                std::ofstream completion(output_folder / "completed.txt");
                completion.exceptions(std::ios::failbit | std::ios::badbit);
                completion << parameter_sets.size() << '\n';
                completion.close();
            } catch (const std::exception& error) {
                std::error_code cleanup_error;
                std::filesystem::remove(output_folder / "completed.txt", cleanup_error);
                std::cerr << "Could not finalize run in " << output_folder << ": " << error.what() << std::endl;
                return 1;
            }
            std::cout << "Staged optimization complete: " << parameter_sets.size()
                      << " trials saved to " << output_folder.string()
                      << std::endl;
            break;
        }

        case 23: {
            // SGFLP 論文用 割当確認ファイル出力
            
            if (argc < 3) {
                std::cerr << "Usage: " << argv[0] << " 23 case22_run_folder [new_output_folder] [--threads N]" << std::endl;
                return 1;
            }
            try {
                int thread_num = 1;
                bool threads_specified = false;
                std::filesystem::path requested_output;
                for (int argument = 3; argument < argc; ++argument) {
                    const std::string option = argv[argument];
                    if (option == "--threads") {
                        if (threads_specified || ++argument == argc) throw std::runtime_error("Specify --threads N once");
                        const std::string value = argv[argument];
                        if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos) {
                            throw std::runtime_error("Thread count must be a positive integer");
                        }
                        thread_num = std::stoi(value);
                        if (thread_num < 1 || thread_num > omp_get_max_threads()) {
                            throw std::runtime_error("Thread count must be between 1 and " + std::to_string(omp_get_max_threads()));
                        }
                        threads_specified = true;
                    } else if (option.rfind("--", 0) == 0 || !requested_output.empty()) {
                        throw std::runtime_error("Usage: 23 case22_run_folder [new_output_folder] [--threads N]");
                    } else {
                        requested_output = option;
                    }
                }
                const auto progress_start = std::chrono::steady_clock::now();
                const auto progress = [&](const std::string& message) {
                    const auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                        std::chrono::steady_clock::now() - progress_start).count();
                    #pragma omp critical(case23_progress)
                    {
                        std::cout << "[Case 23 +" << elapsed << "s] " << message << std::endl;
                    }
                };
                const auto source = std::filesystem::canonical(argv[2]);
                progress("Loading checkpoint: " + source.string());
                const auto read_text = [](const std::filesystem::path& path) {
                    std::ifstream input(path, std::ios::binary);
                    input.exceptions(std::ios::failbit | std::ios::badbit);
                    std::ostringstream text;
                    text << input.rdbuf();
                    return text.str();
                };
                const auto checkpoint = json::parse(read_text(source / "checkpoint.json"));
                if (checkpoint.at("version") != 1) throw std::runtime_error("Unsupported checkpoint version");
                const auto& configuration = checkpoint.at("configuration");
                const auto& parameters = configuration.at("parameters");
                const auto& trials = checkpoint.at("trials");
                const auto mode = configuration.at("anchor_cost_mode").get<std::string>();
                if (mode != "best" && mode != "average") throw std::runtime_error("Invalid anchor cost mode");
                if (configuration.at("mode").get<size_t>() != SGFLP_SA::MODE_MINSUM) {
                    throw std::runtime_error("Case 23 requires min-sum results");
                }
                if (!parameters.is_array() || !trials.is_array() || trials.empty() || trials.size() > parameters.size()) {
                    throw std::runtime_error("Checkpoint contains no valid committed trials");
                }
                std::vector<size_t> stages;
                for (const auto& parameter : parameters) {
                    if (!parameter.is_array() || parameter.size() != 7) throw std::runtime_error("Invalid parameter record");
                    const auto signs = parameter.at(1).get<size_t>();
                    if (stages.empty() || stages.back() != signs) {
                        if (!stages.empty() && signs <= stages.back()) throw std::runtime_error("Invalid sign-stage order");
                        stages.push_back(signs);
                    }
                }
                const auto completed_stages = checkpoint.at("completed_stages").get<size_t>();
                if (completed_stages == 0 || completed_stages > stages.size()) throw std::runtime_error("Invalid completed stages");
                const auto committed_count = std::count_if(parameters.begin(), parameters.end(), [&](const auto& parameter) {
                    return parameter.at(1).template get<size_t>() <= stages.at(completed_stages - 1);
                });
                if (trials.size() != static_cast<size_t>(committed_count)) throw std::runtime_error("Incomplete committed stage");
                progress("Checkpoint ready: " + std::to_string(trials.size()) + " committed solutions (" + mode + ")");

                const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::system_clock::now().time_since_epoch()).count();
                const std::filesystem::path output = !requested_output.empty() ? requested_output :
                    source.parent_path().parent_path() / "case23" /
                        (source.filename().string() + "_" + std::to_string(stamp));
                if (!output.parent_path().empty()) std::filesystem::create_directories(output.parent_path());
                if (!std::filesystem::create_directory(output)) throw std::runtime_error("Output folder already exists");
                std::cout << "Case 23 output folder: " << std::filesystem::absolute(output).string() << std::endl;
                progress("Restoring saved inputs");
                const auto input_folder = output / "input";
                std::filesystem::create_directory(input_folder);
                for (const auto* name : {"domain.cin", "walls.cin", "barriers.cin", "anchors.cin", "inner_point.cin"}) {
                    std::ofstream file(input_folder / name, std::ios::binary);
                    file.exceptions(std::ios::failbit | std::ios::badbit);
                    file << configuration.at("inputs").at(name).get<std::string>();
                    file.close();
                }
                const auto domain = Net_2::read_domain((input_folder / "domain.cin").string());
                auto obstacles = Obstacle_2::read_obstacles((input_folder / "walls.cin").string());
                const auto barriers = Obstacle_2::read_obstacles((input_folder / "barriers.cin").string());
                const auto boundary = Obstacle_2::convert_polygon(domain, false, false, true, Obstacle_2::DOMAIN_NAME);
                obstacles.insert(obstacles.end(), barriers.begin(), barriers.end());
                obstacles.insert(obstacles.end(), boundary.begin(), boundary.end());
                std::vector<Point_2> anchor_points;
                std::istringstream anchor_input(configuration.at("inputs").at("anchors.cin").get<std::string>());
                std::string line;
                while (std::getline(anchor_input, line)) {
                    if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
                    std::istringstream row(line);
                    double anchor_x, anchor_y;
                    if (!(row >> anchor_x >> anchor_y) || !std::isfinite(anchor_x) || !std::isfinite(anchor_y)) {
                        throw std::runtime_error("Invalid saved anchor coordinates");
                    }
                    anchor_points.emplace_back(anchor_x, anchor_y);
                }
                double inner_x, inner_y;
                std::istringstream inner_input(configuration.at("inputs").at("inner_point.cin").get<std::string>());
                if (anchor_points.empty() || !(inner_input >> inner_x >> inner_y) ||
                    !std::isfinite(inner_x) || !std::isfinite(inner_y)) throw std::runtime_error("Invalid saved input points");
                const auto seed = configuration.at("seed").get<unsigned int>();
                Random_Engine::set_seed(seed);
                const auto network = [&]() {
                    progress("Generating network (rDn_size=" + configuration.at("rDn_size").dump() +
                        ", seed=" + std::to_string(seed) + ")");
                    rDn_2 rdn(configuration.at("rDn_size").get<size_t>(), domain);
                    rdn.initialize(Random_Engine::get_engine());
                    progress("Disconnecting obstacle-crossing edges");
                    rdn.disconnect_edges(obstacles);
                    return std::make_shared<rDn_2>(rdn);
                }();
                const auto vertex_count = boost::num_vertices(*network);
                progress("Network ready: " + std::to_string(vertex_count) + " vertices, " +
                    std::to_string(boost::num_edges(*network)) + " edges");
                const auto matches = [](double actual, double expected) {
                    return std::isfinite(actual) && std::isfinite(expected) &&
                        std::abs(actual - expected) <= 1.0e-12 * std::max(1.0, std::abs(expected));
                };
                const auto same_condition = [&](size_t first, size_t second) {
                    for (size_t field = 0; field < 5; ++field) {
                        if (parameters.at(first).at(field) != parameters.at(second).at(field)) return false;
                    }
                    return true;
                };
                std::vector<std::vector<size_t>> groups;
                for (size_t index = 0; index < trials.size(); ++index) {
                    if (groups.empty() || !same_condition(groups.back().back(), index)) groups.emplace_back();
                    groups.back().push_back(index);
                }
                const int worker_count = std::min(thread_num, static_cast<int>(groups.size()));
                std::vector<std::vector<size_t>> worker_indices(static_cast<size_t>(worker_count));
                for (const auto& group : groups) {
                    auto worker = std::min_element(worker_indices.begin(), worker_indices.end(),
                        [](const auto& first, const auto& second) { return first.size() < second.size(); });
                    worker->insert(worker->end(), group.begin(), group.end());
                }
                std::vector<std::shared_ptr<rDn_2>> worker_networks{network};
                for (int worker = 1; worker < worker_count; ++worker) {
                    progress("Cloning network for worker " + std::to_string(worker));
                    worker_networks.push_back(std::make_shared<rDn_2>(*network));
                }
                progress("Parallel export: requested_threads=" + std::to_string(thread_num) +
                    ", workers=" + std::to_string(worker_count) + ", condition_groups=" + std::to_string(groups.size()));
                std::atomic<bool> export_failed{false};
                std::atomic<size_t> exported_count{0};
                std::vector<std::string> worker_errors(static_cast<size_t>(worker_count));
                using Route_Tree = std::vector<std::pair<Net_2::vertex_descriptor, double>>;
                const auto export_worker = [&](int worker_id) {
                    const auto& network = worker_networks.at(static_cast<size_t>(worker_id));
                    std::string line;
                    Route_Tree best_anchor_tree;
                    std::unordered_map<Net_2::vertex_descriptor, Route_Tree> anchor_route_trees;
                    std::unique_ptr<Net_SGFLP> planning_ptr;
                    size_t previous_index = trials.size();
                    try {
                        for (const auto index : worker_indices.at(static_cast<size_t>(worker_id))) {
                            if (export_failed.load()) break;
                            const auto& saved = trials.at(index);
                            const auto& parameter = parameters.at(index);
                            if (saved.at("parameter_index").get<size_t>() != index) throw std::runtime_error("Invalid trial order");
                            const size_t solution_id = static_cast<size_t>(seed) * 1000000 + index + 1;
                            const auto id = std::to_string(solution_id);
                            const auto solution_progress = "Solution " + std::to_string(index + 1) + "/" +
                                std::to_string(trials.size()) + " (id=" + id + ", worker=" + std::to_string(worker_id) + "): ";
                            progress(solution_progress + "Validating saved artifacts");
                            for (const auto* prefix : {"solution_", "distribution_"}) {
                                const auto filename = std::string(prefix) + id + ".csv";
                                if (std::filesystem::file_size(source / filename) != saved.at("files").at(filename).get<uintmax_t>()) {
                                    throw std::runtime_error("Saved artifact size differs: " + filename);
                                }
                            }
                            for (const auto& coordinates : saved.at("coordinates")) {
                                const auto vertex = coordinates.at(0).get<Net_2::vertex_descriptor>();
                                if (vertex >= vertex_count || coordinates.at(1).get<double>() != (*network)[vertex]->x() ||
                                    coordinates.at(2).get<double>() != (*network)[vertex]->y()) {
                                    throw std::runtime_error("Regenerated entity coordinates differ from checkpoint");
                                }
                            }
                            using Layout = std::pair<std::vector<Net_2::vertex_descriptor>, std::vector<Net_2::vertex_descriptor>>;
                            const auto layout = saved.at("solution").get<Layout>();
                            if (layout.first.size() != parameter.at(0).get<size_t>() || layout.second.size() != parameter.at(1).get<size_t>()) {
                                throw std::runtime_error("Saved entity counts differ from parameters");
                            }
                            const bool reuse_planning = planning_ptr && same_condition(index, previous_index);
                            if (!reuse_planning) {
                                if (planning_ptr) {
                                    planning_ptr->clear();
                                    if (boost::num_vertices(*network) != vertex_count) {
                                        throw std::runtime_error("Dummy vertices remained after clearing the previous layout");
                                    }
                                }
                                else planning_ptr = std::make_unique<Net_SGFLP>(network);
                            }
                            auto& planning = *planning_ptr;
                            try {
                                progress(solution_progress + "Restoring layout and demand points");
                                if (!reuse_planning) {
                                    planning.set_demands(Point_2(inner_x, inner_y));
                                    planning.set_facility_visible_length(parameter.at(2).get<double>());
                                    planning.set_sign_visible_length(parameter.at(3).get<double>());
                                    planning.set_anchor_visible_length(parameter.at(4).get<double>());
                                    planning.initialize_anchors(anchor_points);
                                }
                                const auto demands = planning.get_demands();
                                const std::unordered_set<Net_2::vertex_descriptor> demand_set(demands.begin(), demands.end());
                                const auto anchors = planning.get_anchors();
                                if (anchors != saved.at("anchors").get<std::vector<Net_2::vertex_descriptor>>()) {
                                    throw std::runtime_error("Restored anchors differ from checkpoint");
                                }
                                std::unordered_set<Net_2::vertex_descriptor> occupied(anchors.begin(), anchors.end());
                                const auto points_for = [&](const auto& vertices) {
                                    std::vector<Point_2> points;
                                    for (const auto vertex : vertices) {
                                        if (!demand_set.count(vertex) || !occupied.insert(vertex).second) {
                                            throw std::runtime_error("Invalid or overlapping saved entity");
                                        }
                                        points.emplace_back((*network)[vertex]->x(), (*network)[vertex]->y());
                                    }
                                    return points;
                                };
                                if (reuse_planning) {
                                    points_for(layout.first);
                                    points_for(layout.second);
                                    progress(solution_progress + "Reusing cached trees and updating layout assignments");
                                    if (planning.get_facilities() != layout.first || planning.get_signs() != layout.second) {
                                        planning.update_facility_and_sign_setting(layout.first, layout.second);
                                    }
                                } else {
                                    planning.initialize_facilities(points_for(layout.first));
                                    planning.initialize_signs(points_for(layout.second));
                                }
                                if (planning.get_facilities() != layout.first || planning.get_signs() != layout.second) {
                                    throw std::runtime_error("Restored layout differs from checkpoint");
                                }
                                if (!reuse_planning) {
                                    progress(solution_progress + "Building shortest path trees");
                                    planning.initialize_trees();
                                    progress(solution_progress + "Restoring recognition and navigation assignments");
                                    planning.initialize_assignments();
                                }
                                const std::vector<Net_2::vertex_descriptor> dummy_vertices{
                                    planning.get_dummy_vertex_anchors(), planning.get_dummy_vertex_facilities(),
                                    planning.get_dummy_vertex_signs()};
                                auto ordered_dummy_vertices = dummy_vertices;
                                std::sort(ordered_dummy_vertices.begin(), ordered_dummy_vertices.end());
                                if (boost::num_vertices(*network) != vertex_count + 3 ||
                                    ordered_dummy_vertices != std::vector<Net_2::vertex_descriptor>{vertex_count, vertex_count + 1, vertex_count + 2}) {
                                    throw std::runtime_error("Restored layout has invalid dummy vertices");
                                }
                                const auto check_dummy_connections = [&](Net_2::vertex_descriptor dummy, auto expected) {
                                    const auto adjacent = boost::adjacent_vertices(dummy, *network);
                                    std::vector<Net_2::vertex_descriptor> actual(adjacent.first, adjacent.second);
                                    std::sort(actual.begin(), actual.end());
                                    std::sort(expected.begin(), expected.end());
                                    if (actual != expected) throw std::runtime_error("Dummy connections differ from the restored layout");
                                };
                                check_dummy_connections(planning.get_dummy_vertex_anchors(), anchors);
                                check_dummy_connections(planning.get_dummy_vertex_facilities(), layout.first);
                                check_dummy_connections(planning.get_dummy_vertex_signs(), layout.second);
                                const auto navigation = planning.get_navigation_assignment();
                                if (mode == "best" && best_anchor_tree.empty()) best_anchor_tree = planning.get_anchor_shortest_path_tree();
                                if (mode == "average") {
                                    const std::vector<Net_2::vertex_descriptor> prohibited_vertices{
                                        planning.get_dummy_vertex_facilities(), planning.get_dummy_vertex_signs(),
                                        planning.get_dummy_vertex_anchors()};
                                    for (const auto anchor : anchors) {
                                        if (!anchor_route_trees.count(anchor)) {
                                            progress(solution_progress + "Preparing average route tree for anchor " + std::to_string(anchor));
                                            anchor_route_trees.emplace(anchor, network->calculate_shortest_path_tree(
                                                anchor, Net_2::MODE_ROUTE, true, true, prohibited_vertices));
                                        }
                                    }
                                }
                                struct Anchor_Encounter {
                                    Net_2::vertex_descriptor target_anchor;
                                    bool reachable;
                                    int entity_type;
                                    Net_2::vertex_descriptor recognition_vertex;
                                    Net_2::vertex_descriptor entity;
                                    double recognition_distance;
                                    size_t pattern;
                                    double cost;
                                };
                                struct First_Recognition {
                                    unsigned char state = 0;
                                    bool reachable = false;
                                    int entity_type = -1;
                                    Net_2::vertex_descriptor recognition_vertex = 0;
                                    Net_2::vertex_descriptor entity = 0;
                                    Net_2::vertex_descriptor target_anchor = 0;
                                };
                                std::vector<First_Recognition> direct_recognition(vertex_count);
                                std::deque<std::pair<Net_2::vertex_descriptor, double>> single_vertex{{0, 0.0}};
                                for (const auto demand : demands) {
                                    single_vertex.front().first = demand;
                                    auto& recognition = direct_recognition.at(demand);
                                    std::tie(recognition.entity_type, recognition.recognition_vertex, recognition.entity) =
                                        planning.find_first_entity(single_vertex);
                                }
                                std::unordered_map<Net_2::vertex_descriptor, std::vector<First_Recognition>> recognition_trees;
                                std::unordered_map<Net_2::vertex_descriptor, double> remaining_costs;
                                std::vector<Net_2::vertex_descriptor> pending_vertices;
                                const auto calculate_anchor_encounters = [&](Net_2::vertex_descriptor demand) {
                                    std::vector<Anchor_Encounter> encounters;
                                    const auto append_tree = [&](Net_2::vertex_descriptor root, const Route_Tree& tree) {
                                        auto& cache = recognition_trees[root];
                                        if (cache.empty()) {
                                            cache.resize(tree.size());
                                            cache.at(root).state = 2;
                                            cache.at(root).reachable = true;
                                            cache.at(root).target_anchor = root;
                                            if (mode != "best") {
                                                cache.at(root).entity_type = direct_recognition.at(root).entity_type;
                                                cache.at(root).recognition_vertex = direct_recognition.at(root).recognition_vertex;
                                                cache.at(root).entity = direct_recognition.at(root).entity;
                                            }
                                        }
                                        pending_vertices.clear();
                                        auto current = demand;
                                        while (cache.at(current).state == 0) {
                                            cache.at(current).state = 1;
                                            const auto& entry = tree.at(current);
                                            if (entry.first == current || entry.first == Net_2::null_vertex() ||
                                                !std::isfinite(entry.second) || entry.second == std::numeric_limits<double>::max()) {
                                                cache.at(current).state = 2;
                                                break;
                                            }
                                            pending_vertices.push_back(current);
                                            current = entry.first;
                                        }
                                        if (cache.at(current).state == 1) throw std::runtime_error("Cycle in anchor route tree");
                                        for (auto pending = pending_vertices.rbegin(); pending != pending_vertices.rend(); ++pending) {
                                            const auto vertex = *pending;
                                            const auto parent = tree.at(vertex).first;
                                            auto& recognition = cache.at(vertex);
                                            recognition = cache.at(parent);
                                            recognition.state = 2;
                                            if (mode == "best" && parent == root) recognition.target_anchor = vertex;
                                            const auto& direct = direct_recognition.at(vertex);
                                            if (recognition.reachable && direct.entity_type != -1) {
                                                recognition.entity_type = direct.entity_type;
                                                recognition.recognition_vertex = vertex;
                                                recognition.entity = direct.entity;
                                            }
                                        }
                                        const auto& first = cache.at(demand);
                                        const auto target = mode == "best" ? first.target_anchor : root;
                                        if (!first.reachable) {
                                            if (mode == "best") throw std::runtime_error("Demand cannot reach any anchor");
                                            encounters.push_back({target, false, -1, 0, 0, 0.0, Net_SGFLP::COST_PATTERN_Duncovered, 0.0});
                                            return;
                                        }
                                        double distance = 0.0;
                                        double cost = tree.at(demand).second - tree.at(target).second;
                                        size_t pattern = Net_SGFLP::COST_PATTERN_Duncovered;
                                        if (first.entity_type != -1) {
                                            distance = tree.at(demand).second - tree.at(first.recognition_vertex).second;
                                            auto remaining = remaining_costs.find(first.recognition_vertex);
                                            if (remaining == remaining_costs.end()) {
                                                const auto value = planning.calculate_cost(first.recognition_vertex, mode == "best");
                                                remaining = remaining_costs.emplace(first.recognition_vertex, value.second).first;
                                            }
                                            cost = distance + remaining->second;
                                            switch (first.entity_type) {
                                                case 0:
                                                    pattern = Net_SGFLP::COST_PATTERN_DoutA;
                                                    break;
                                                case 1:
                                                    pattern = Net_SGFLP::COST_PATTERN_DoutF;
                                                    break;
                                                case 2:
                                                    pattern = Net_SGFLP::COST_PATTERN_DoutS;
                                                    break;
                                                default:
                                                    throw std::runtime_error("Invalid first entity type in anchor encounter");
                                            }
                                        }
                                        encounters.push_back({target, true, first.entity_type, first.recognition_vertex, first.entity, distance, pattern, cost});
                                    };
                                    if (mode == "best") {
                                        append_tree(planning.get_dummy_vertex_anchors(), best_anchor_tree);
                                    } else {
                                        for (const auto anchor : anchors) {
                                            append_tree(anchor, anchor_route_trees.at(anchor));
                                        }
                                    }
                                    return encounters;
                                };
                                const auto position = [&](Net_2::vertex_descriptor vertex) -> json {
                                    const auto node = (*network)[vertex];
                                    return {{"node_id", vertex}, {"x", node->x()}, {"y", node->y()}, {"z", 0.0}};
                                };
                                const auto entity_ref = [](const std::string& type, Net_2::vertex_descriptor vertex) -> json {
                                    return {{"type", type}, {"node_id", vertex}};
                                };
                                const auto type_for = [&](Net_2::vertex_descriptor vertex) -> std::string {
                                    if (std::find(anchors.begin(), anchors.end(), vertex) != anchors.end()) return "anchor";
                                    if (std::find(layout.first.begin(), layout.first.end(), vertex) != layout.first.end()) return "facility";
                                    if (std::find(layout.second.begin(), layout.second.end(), vertex) != layout.second.end()) return "sign";
                                    return "";
                                };
                                const auto sign_destination = [&](Net_2::vertex_descriptor sign) -> json {
                                    const auto destination = navigation.at(sign);
                                    const auto type = type_for(destination);
                                    if (type.empty()) return nullptr;
                                    return entity_ref(type, destination);
                                };
                                json entities = json::array();
                                const auto add_entities = [&](const std::string& type, const auto& vertices) {
                                    for (size_t entity_index = 0; entity_index < vertices.size(); ++entity_index) {
                                        auto entity = position(vertices.at(entity_index));
                                        entity["type"] = type;
                                        entity["index"] = entity_index;
                                        if (type == "sign") entity["next_entity"] = sign_destination(vertices.at(entity_index));
                                        entities.push_back(std::move(entity));
                                    }
                                };
                                add_entities("anchor", anchors);
                                add_entities("facility", layout.first);
                                add_entities("sign", layout.second);
                                json metadata = {{"schema_version", 1}, {"source_run", source.string()},
                                    {"solution_id", solution_id}, {"parameter_index", index}, {"seed", seed},
                                    {"rDn_size", configuration.at("rDn_size")}, {"anchor_cost_mode", mode},
                                    {"sampling_policy", configuration.at("sampling_policy")},
                                    {"trial", parameter.at(5)}, {"facility_visible_length", parameter.at(2)},
                                    {"sign_visible_length", parameter.at(3)}, {"anchor_visible_length", parameter.at(4)},
                                    {"recognition_priority", {"anchor", "facility", "sign"}},
                                    {"navigation_restoration", "recomputed"}};
                                const auto temporary = output / ("assignment_" + id + ".json.tmp");
                                std::ofstream report(temporary);
                                report.exceptions(std::ios::failbit | std::ios::badbit);
                                report << "{\"metadata\":" << metadata.dump() << ",\"entities\":" << entities.dump() << ",\"demands\":[\n";
                                std::ifstream distribution(source / ("distribution_" + id + ".csv"));
                                distribution.exceptions(std::ios::badbit);
                                if (!distribution || !std::getline(distribution, line)) throw std::runtime_error("Missing saved demand distribution");
                                if (!line.empty() && line.back() == '\r') line.pop_back();
                                if (line != "solution_id,seed,trial,node_id,x,y,z,accessibility,pattern") {
                                    throw std::runtime_error("Unsupported distribution header");
                                }
                                std::unordered_set<Net_2::vertex_descriptor> seen;
                                double total_cost = 0.0;
                                progress(solution_progress + "Computing recognition cases and writing " + std::to_string(demands.size()) + " demands");
                                auto last_demand_progress = std::chrono::steady_clock::now();
                                while (std::getline(distribution, line)) {
                                    if (std::count(line.begin(), line.end(), ',') != 8) throw std::runtime_error("Invalid distribution record");
                                    std::replace(line.begin(), line.end(), ',', ' ');
                                    std::istringstream row(line);
                                    size_t row_id, row_seed, row_trial, pattern;
                                    Net_2::vertex_descriptor demand;
                                    double demand_x, demand_y, demand_z, expected_cost;
                                    std::string extra;
                                    if (!(row >> row_id >> row_seed >> row_trial >> demand >> demand_x >> demand_y >> demand_z >> expected_cost >> pattern) ||
                                        row >> extra || row_id != solution_id || row_seed != seed || row_trial != parameter.at(5).get<size_t>() ||
                                        !demand_set.count(demand) || !seen.insert(demand).second || demand_z != 0.0 ||
                                        demand_x != (*network)[demand]->x() || demand_y != (*network)[demand]->y()) {
                                        throw std::runtime_error("Saved demand IDs or coordinates differ from regenerated network");
                                    }
                                    const auto assigned_anchor = planning.get_assigned_anchor_to_demand(demand);
                                    const auto assigned_facility = planning.get_assigned_facility_to_demand(demand);
                                    const auto assigned_sign = planning.get_assigned_sign_to_demand(demand);
                                    auto record = position(demand);
                                    record["direct_assignments"] = {
                                        {"anchor", assigned_anchor.first ? entity_ref("anchor", assigned_anchor.second) : json(nullptr)},
                                        {"facility", assigned_facility.first ? entity_ref("facility", assigned_facility.second) : json(nullptr)},
                                        {"sign", assigned_sign.first ? entity_ref("sign", assigned_sign.second) : json(nullptr)}};
                                    json selected = nullptr;
                                    std::string fallback_reason = "no_direct_assignment";
                                    if (assigned_anchor.first) selected = entity_ref("anchor", assigned_anchor.second);
                                    else if (assigned_facility.first) selected = entity_ref("facility", assigned_facility.second);
                                    else if (assigned_sign.first) {
                                        if (!sign_destination(assigned_sign.second).is_null()) selected = entity_ref("sign", assigned_sign.second);
                                        else fallback_reason = "sign_without_destination";
                                    }
                                    record["assigned_entity"] = selected;
                                    record["status"] = selected.is_null() ? fallback_reason : "direct_assignment";
                                    std::pair<size_t, double> cost;
                                    record["anchor_cases"] = json::array();
                                    if (selected.is_null()) {
                                        const auto encounters = calculate_anchor_encounters(demand);
                                        const auto reachable = std::count_if(encounters.begin(), encounters.end(), [](const auto& encounter) { return encounter.reachable; });
                                        if (reachable == 0) throw std::runtime_error("No reachable anchor in restored encounters");
                                        double case_total = 0.0;
                                        for (size_t case_index = 0; case_index < encounters.size(); ++case_index) {
                                            const auto& encounter = encounters.at(case_index);
                                            json anchor_case = {{"anchor_index", mode == "best" ?
                                                static_cast<size_t>(std::find(anchors.begin(), anchors.end(), encounter.target_anchor) - anchors.begin()) : case_index},
                                                {"target_anchor", entity_ref("anchor", encounter.target_anchor)},
                                                {"reachable", encounter.reachable}, {"weight", encounter.reachable ? 1.0 / reachable : 0.0},
                                                {"status", encounter.reachable ? (encounter.entity_type == -1 ? "no_recognition" : "recognized") : "unreachable"},
                                                {"first_entity", nullptr}, {"recognition_point", nullptr}, {"recognition_distance", nullptr},
                                                {"cost", nullptr}, {"pattern", nullptr}};
                                            if (encounter.reachable) {
                                                anchor_case["cost"] = encounter.cost;
                                                anchor_case["pattern"] = encounter.pattern;
                                                case_total += encounter.cost;
                                                if (encounter.entity_type != -1) {
                                                    const std::string type = encounter.entity_type == 0 ? "anchor" : encounter.entity_type == 1 ? "facility" : "sign";
                                                    anchor_case["first_entity"] = entity_ref(type, encounter.entity);
                                                    anchor_case["recognition_point"] = position(encounter.recognition_vertex);
                                                    anchor_case["recognition_distance"] = encounter.recognition_distance;
                                                }
                                            }
                                            record["anchor_cases"].push_back(std::move(anchor_case));
                                        }
                                        cost = {mode == "best" ? encounters.front().pattern : Net_SGFLP::COST_PATTERN_Daverage,
                                            case_total / reachable};
                                    } else {
                                        cost = planning.calculate_cost(demand, mode == "best");
                                    }
                                    if (cost.first != pattern || !matches(cost.second, expected_cost)) {
                                        throw std::runtime_error("Restored demand cost differs for node " + std::to_string(demand));
                                    }
                                    record["cost"] = cost.second;
                                    record["pattern"] = cost.first;
                                    if (seen.size() > 1) report << ",\n";
                                    report << record.dump();
                                    total_cost += cost.second;
                                    const auto now = std::chrono::steady_clock::now();
                                    if (now - last_demand_progress >= std::chrono::seconds(5) || seen.size() == demands.size()) {
                                        progress(solution_progress + "Demands processed: " + std::to_string(seen.size()) + "/" +
                                            std::to_string(demands.size()));
                                        last_demand_progress = now;
                                    }
                                }
                                if (!distribution.eof() || seen.size() != demands.size() || !matches(total_cost, saved.at("cost").get<double>())) {
                                    throw std::runtime_error("Demand coverage or full cost differs from checkpoint");
                                }
                                report << "\n],\"verification\":" << json({{"demand_count", demands.size()}, {"full_cost", total_cost},
                                    {"saved_full_cost", saved.at("cost")}, {"coordinates_and_costs_match", true}}).dump() << "}\n";
                                report.close();
                                std::filesystem::rename(temporary, output / ("assignment_" + id + ".json"));
                                previous_index = index;
                                const auto completed = exported_count.fetch_add(1) + 1;
                                progress(solution_progress + "Exported solution (" + std::to_string(demands.size()) + " demands)");
                                progress("Completed " + std::to_string(completed) + "/" + std::to_string(trials.size()) + " solutions");
                            } catch (...) {
                                planning.clear();
                                throw;
                            }
                        }
                    } catch (...) {
                        if (planning_ptr) planning_ptr->clear();
                        throw;
                    }
                    if (planning_ptr) planning_ptr->clear();
                    if (boost::num_vertices(*network) != vertex_count) throw std::runtime_error("Dummy vertices remained after export");
                };
                #pragma omp parallel for schedule(static) num_threads(worker_count)
                for (int worker = 0; worker < worker_count; ++worker) {
                    try {
                        export_worker(worker);
                    } catch (const std::exception& error) {
                        worker_errors.at(static_cast<size_t>(worker)) = error.what();
                        export_failed.store(true);
                    } catch (...) {
                        worker_errors.at(static_cast<size_t>(worker)) = "Unknown export error";
                        export_failed.store(true);
                    }
                }
                for (size_t worker = 0; worker < worker_errors.size(); ++worker) {
                    if (!worker_errors.at(worker).empty()) {
                        throw std::runtime_error("Worker " + std::to_string(worker) + ": " + worker_errors.at(worker));
                    }
                }
                if (exported_count.load() != trials.size()) throw std::runtime_error("Not all solutions were exported");
                std::ofstream completion(output / "completed.txt.tmp");
                completion.exceptions(std::ios::failbit | std::ios::badbit);
                completion << trials.size() << '\n';
                completion.close();
                std::filesystem::rename(output / "completed.txt.tmp", output / "completed.txt");
                progress("Complete: " + std::to_string(trials.size()) + " solutions exported.");
            } catch (const std::exception& error) {
                std::cerr << "Case 23 failed: " << error.what() << std::endl;
                return 1;
            }
            break;
        }

        default:
            break;
    }

    return EXIT_SUCCESS;

}