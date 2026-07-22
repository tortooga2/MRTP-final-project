#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <fstream>
#include <iostream>
#include <vector>
#include <string>


using namespace std;



// Define the name of our ROS 2 node class
class MapSaver : public rclcpp::Node
{
public:
    MapSaver() : Node("map_saver_node")
    {
        // 1. Create a subscriber for the "map" topic
        //    - The callback function is 'map_callback'
        //    - The quality of service (QoS) is '1' (keep last message)
        //    - We use a custom QoS profile to ensure we get a latched map topic
        auto qos_profile = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

        subscriber_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/global_costmap/costmap", 
            qos_profile,
            std::bind(&MapSaver::map_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Map Saver Node started. Waiting for 'map' topic...");

        filter = generate_circle_filter(5);
    }

private:

    int is_init_cost_map = 0;
    vector<vector<float>> init_cost_map;
    vector<vector<float>> filter; 
    vector<vector<float>> new_cost_map;


    vector<vector<float>> generate_circle_filter(int size){
        vector<vector<float>> filter;
        filter.resize(size, vector<float>(size, 0.0f));
        for(int x = 0; x < size; x++){
            for(int y = 0; y < size; y++){
                float dist = sqrt(pow(x - size/2, 2) + pow(y - size/2, 2));
                if(dist <= size/2){
                    filter[x][y] = dist / (size/2.0f);
                }else{
                    filter[x][y] = 0.0f;
                }
            }
        }

        return filter;
    }

    vector<vector<float>> apply_filter(const vector<vector<float>>& cost_map, const vector<vector<float>>& filter){
        int filter_size = filter.size();
        int offset = filter_size / 2;
        int map_height = cost_map.size();
        int map_width = cost_map[0].size();

        vector<vector<float>> filtered_map = cost_map;

        for(int y = offset; y < map_height - offset; y++){
            for(int x = offset; x < map_width - offset; x++){
                float sum = 0.0;
                for(int fy = 0; fy < filter_size; fy++){
                    for(int fx = 0; fx < filter_size; fx++){
                        sum += cost_map[y + fy - offset][x + fx - offset] * filter[fy][fx];
                    }
                }
                filtered_map[y][x] = sum / (filter_size * filter_size);
            }
        }

        return filtered_map;
    }

    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Received a map message.");

        // 2. Extract the data array
        // The OccupancyGrid message contains a 'data' field which is a std::vector<int8>
        const std::vector<int8_t>& map_data = msg->data;
        const size_t map_width = msg->info.width;
        const size_t map_height = msg->info.height;

        if (is_init_cost_map == 0) {
            init_cost_map.resize(map_height, vector<float>(map_width, 0.0f));
            for (size_t y = 0; y < map_height; ++y) {
                for (size_t x = 0; x < map_width; ++x) {
                    size_t index = y * map_width + x;
                    init_cost_map[y][x] = static_cast<float>(map_data[index]);
                }
            }
            new_cost_map.resize(map_height, vector<float>(map_width, 0.0f));
            RCLCPP_INFO(this->get_logger(), "Initial cost map saved.");
            is_init_cost_map = 1;
        }
        else{
            
            

            for (size_t y = 0; y < map_height; ++y) {
                for (size_t x = 0; x < map_width; ++x) {
                    size_t index = y * map_width + x;
                    new_cost_map[y][x] = (static_cast<float>(map_data[index]) - init_cost_map[y][x]) / 100.0;
                }
            }

            
            vector<vector<float>> filtered_map = apply_filter(new_cost_map, filter);
            //vector<vector<float>> filtered_map = new_cost_map;

            

            


            float max1_value = -1.0f;
            int max1_x = -1;
            int max1_y = -1;

            for (size_t y = 0; y < map_height; ++y) {
                for (size_t x = 0; x < map_width; ++x) {
                    if (filtered_map[y][x] > max1_value) {
                        max1_value = filtered_map[y][x];
                        max1_x = (int)x;
                        max1_y = (int)y;
                    }
                }
            }

            // Check if the strongest peak is significant (e.g., above 0.30)
            if (max1_value < 0.20f) {
                RCLCPP_INFO(this->get_logger(), "No significant blob found.");
                return; // Exit if the max isn't high enough
            }

            RCLCPP_INFO(this->get_logger(), "Blob 1 Found At: %d, %d (Value: %.2f)", max1_x, max1_y, max1_value);


            int exclusion_radius = 100; // Adjust this based on expected blob size

            // Nullify the area around the first maximum
            for (size_t y = 0; y < map_height; ++y) {
                for (size_t x = 0; x < map_width; ++x) {
                    // Calculate the squared distance to avoid a slow square root
                    int dx = x - max1_x;
                    int dy = y - max1_y;
                    if (dx * dx + dy * dy < exclusion_radius * exclusion_radius) {
                        filtered_map[y][x] = 0.0f;
                    }
                }
            }

            // --- Step 2: Find the second (remaining strongest) maximum ---
            float max2_value = -1.0f;
            int max2_x = -1;
            int max2_y = -1;

            for (size_t y = 0; y < map_height; ++y) {
                for (size_t x = 0; x < map_width; ++x) {
                    if (filtered_map[y][x] > max2_value) {
                        max2_value = filtered_map[y][x];
                        max2_x = (int)x;
                        max2_y = (int)y;
                    }
                }
            }

            // Check if the second peak is also significant
            if (max2_value > 0.20f) {
                RCLCPP_INFO(this->get_logger(), "Blob 2 Found At: %d, %d (Value: %.2f)", max2_x, max2_y, max2_value);
            } else {
                RCLCPP_INFO(this->get_logger(), "Only one significant blob found.");
            }


        }



        
        
    }

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr subscriber_;
};

// Main function to initialize and run the node
int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    // The node will spin until rclcpp::shutdown() is called in the callback
    rclcpp::spin(std::make_shared<MapSaver>()); 
    RCLCPP_INFO(rclcpp::get_logger("map_saver"), "Map Saver Node stopped.");
    return 0;
}