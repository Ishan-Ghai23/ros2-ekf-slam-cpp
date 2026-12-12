#include <memory>
#include <cstdlib> 
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <vector>
#include <functional>
#include <sstream>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/point.hpp"
#include <cmath>
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include <fstream> 
#include <limits>
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int64.hpp"
struct Pose{
    double x;
    double y;
    double yaw;

};

struct point{
    int count;
    double x;
    double y;
};

Pose coords;
point data_points;
std::vector<point> Record_data;
class create_point : public rclcpp::Node{

    public:
        double latest_x = 0.0;
        double latest_y = 0.0;
        int latest_land = 0;

        std::string point_flag = "";
        

    create_point() : Node("data_point"){
        
        

        latest_x_sub=  this->create_subscription<std_msgs::msg::Float64>(
            "/latest_x",
            10,
            std::bind(&create_point::x_callback, this, std::placeholders::_1)
        );

        latest_y_sub=  this->create_subscription<std_msgs::msg::Float64>(
            "/latest_y",
            10,
            std::bind(&create_point::y_callback, this, std::placeholders::_1)
        );

        latest_land_sub = this->create_subscription<std_msgs::msg::Int64>(
            "/latest_land",
            10,
            std::bind(&create_point::land_callback , this, std::placeholders::_1)
        );

        flag_sub = this->create_subscription<std_msgs::msg::String>(
            "/flag",
            10,
            std::bind(&create_point::flagcallback, this, std::placeholders::_1)


        );
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&create_point::record_data, this)
        );
    }


    private:
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub;
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr latest_x_sub;
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr latest_y_sub;
        rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr latest_land_sub;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr flag_sub;
        rclcpp::TimerBase::SharedPtr timer_;

       

        void flagcallback(const std_msgs::msg::String msg){
            if(msg.data == "p")
            {
                point_flag = "s";
                std::cout<< "Got flag k"<< std::endl;

            }
            else if(msg.data == "l"){
                point_flag = "p";
                std::cout<< "Got flag l"<< std::endl;

            }else if (msg.data == "o"){
                point_flag = "e";
                std::cout<< "Got flag o"<< std::endl;


            }

        }
        int count = 0;
        void x_callback(const std_msgs::msg::Float64 msg){
            latest_x = msg.data;
        }
        void y_callback(std_msgs::msg::Float64 msg){
            latest_y = msg.data;
        }
        void land_callback(std_msgs::msg::Int64 msg){
            latest_land = msg.data;
        }
        void record_data(){
            if(point_flag == "s"){
                if(latest_land == 0 ){
                    return;
                }
                bool found = false;
                for(int i = 0 ; i < Record_data.size();i++){
                    if(Record_data[i].count == latest_land){
                        found = true;
                        break;
                    }   
                }

                if(found){
                      return;
                }
                data_points.count = latest_land;
                data_points.x = latest_x;
                data_points.y = latest_y;
                Record_data.emplace_back(data_points);                 
            }
            else if (point_flag == "p"){
                std::cout << "Recording Paused" << std::endl;
            }
            else if(point_flag == "e"){
                size_t remainder = Record_data.size() % 10;

                if (remainder != 0) {
                        Record_data.resize(Record_data.size() - remainder);
                }

                int value;
                std::cout << "Recording ended" << std::endl;
                std::cout << "-----------------------------Total List--------------------------" << std::endl;
                for(const auto &i : Record_data){
                    std::cout << "Count : " << i.count << " :  X Point = " << i.x << " :  Y Point = " << i.y << std::endl;
                }
                std::cout << "Would you like to save this data \n Enter [1] to save and end the program \n Enter [2] to not save and Keep the program Active\nEnter [3] To end the program\n Enter choice" << std::endl;
                std::cin >> value;
                if(value == 1){

                    std::string filename;
                    std::string file_type = ".txt";
                    std::string full_filename;
                    std::cout << "Enter the file name you want to save the data to: ";
                    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
                    std::getline(std::cin, filename);
                    
                    full_filename = filename + file_type;
                    std::cout << "Filename entered: " << full_filename << std::endl;

                    std::ofstream outFile1(full_filename);
                    if (!outFile1.is_open()) {
                        std::cout << "Error opening file!" << std::endl;
                         std::exit(EXIT_FAILURE);
                        
                    }
                
                    // Log the number of poses to be saved
                    std::cout << "Waypoints: values being saved" << std::endl;
                    // Write each pose to the file
                    for (const auto& element : Record_data) {
                        outFile1 << "Point: "<< element.count <<"X: " << element.x << " Y: " << element.y  << std::endl;
                    }
                
                    std::cout << "Data written to file." << std::endl;
                
                    // Close the file
                    outFile1.close();
                    std::cout << "Finished Adding elements to the file => " << full_filename << " " << std::endl;


                    std::exit(EXIT_SUCCESS);

                }else if(value == 2){
                    std::cout << "Program active"<<std::endl;


                }else if (value==3){
                    std::cout << "Program ended : file not saved "<<std::endl;
                    std::exit(EXIT_SUCCESS);
                }

            }
            
        }

        
};


int main(int argc ,char * argv[]){
    rclcpp::init(argc,argv);
    auto node = std::make_shared<create_point>();
    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;

}