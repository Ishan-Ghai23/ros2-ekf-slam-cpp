#include <iostream>
#include <vector>
#include <math.h>
#include <cmath>
#include <fstream>
#include <memory>
#include <cstdlib> 
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <functional>
#include <sstream>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/point.hpp"
#include <cmath>
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int64.hpp"
#include <limits>
#include <array>
struct odom_data{
    double x;
    double y;
    double yaw;

};

struct landmark_pose{
    int land_mark;
    double x_pose;
    double y_pose;
    
};

struct h_pose{
    double range;
    double theta;
    int landmark_id; 
    
};
struct d_value{
    double value;
    int landmark_id;  
};
struct lidar_values{
    double range;
    double theta;
};
struct time_struc
{
    rclcpp::Time time_stamp;
    int land_mark;
    double land_mark_x;
    double land_mark_y;
};
bool run_once = false;
bool first_landmark = false;
odom_data odom_sensor;
lidar_values scan_sensor;
void f_fucntion (std::vector<double> &x_state ,double linear_vel, double angualr_vel,double theta,double dt){
    int row =x_state.size();
    double new_x = 0.0;
    double new_y = 0.0;
    double new_theta = 0.0;
    new_x = x_state[0] + (linear_vel * std::cos(theta)*dt);
    new_y = x_state[1] + (linear_vel * std::sin(theta)*dt);
    new_theta = x_state[2] + (angualr_vel*dt);
    x_state[0] =new_x;
    x_state[1] =new_y;
    x_state[2] =new_theta;

};
void build_F(std::vector<std::vector<double>> &F,double linear_vel,double theta,double dt){

    F[0][2]= (- linear_vel * std::sin(theta)*dt);
    F[1][2]= (linear_vel * std::cos(theta)*dt);

}
std::vector<std::vector<double>> compute_H(const std::vector<double>& x, int landmarkid,std::vector<time_struc> &landmark) {
    int state_size = 23;
    std::vector<std::vector<double>> H(2, std::vector<double>(state_size, 0.0));
    //get the correct landmark 
    int landmark_id = -1;
    int saved_i = 0;
    for(int i = 0 ; i < landmark.size();i++){
        if(landmark[i].land_mark == landmarkid){
            landmark_id = i;
            break;
        }
    }
    if(landmark_id == -1) return H;

    double x_robot = x[0];
    double y_robot = x[1];
    double theta = x[2];
    
    int l_idx_x = 3 + (landmark_id * 2);
    int l_idx_y = l_idx_x + 1;
    double lx = x[l_idx_x];
    double ly = x[l_idx_y];
    
    double dx = lx - x_robot;
    double dy = ly - y_robot;
    double d = sqrt(dx*dx + dy*dy);
    double d_sq = d * d;
    
    if (d < 0.0001) d = 0.0001;
    if (d_sq < 0.0001) d_sq = 0.0001;
    
    // ROW 0: derivatives of range
    H[0][0] = -dx / d;         // ∂range/∂x
    H[0][1] = -dy / d;         // ∂range/∂y
    H[0][2] = 0;               // ∂range/∂theta
    H[0][l_idx_x] = dx / d;    // ∂range/∂lx
    H[0][l_idx_y] = dy / d;    // ∂range/∂ly
    
    // ROW 1: derivatives of theta
    H[1][0] = -dy / d_sq;      // ∂theta/∂x
    H[1][1] = dx / d_sq;       // ∂theta/∂y
    H[1][2] = -1;              // ∂theta/∂theta
    H[1][l_idx_x] = dy / d_sq; // ∂theta/∂lx
    H[1][l_idx_y] = -dx / d_sq;// ∂theta/∂ly
    
    return H;
}
std::vector<std::vector<double>> H_transpoe(std::vector<std::vector<double>> H){
    int n = H.size();
    int m = H[0].size();
    std::vector<std::vector<double>> H_T(m, std::vector<double>(n, 0.0));
    for(int i =0;i<n;i++){
        for(int j=0;j<m;j++){
            H_T[j][i]= H[i][j];
        }
    }

    return H_T;

}
void h_function(std::vector<double> &x_state,std::vector<time_struc> &landmark,std::vector<h_pose> &h_values){
    int state_landmark = 20;
    double current_pose_x = x_state[0];
    double current_pose_y = x_state[1];
    double current_theta = x_state[2];
    double range = 0.0;
    double land_theta = 0.0;
    int landmark_id;
    for(int i = 0 ; i <10 ; i++){
        if(landmark[i].land_mark == 0){
            continue;
        }

        int idx = 3+ (i*2);
        double dx = x_state[idx] - current_pose_x;
        double dy = x_state[idx+1] - current_pose_y;
        land_theta = (std::atan2(dy,dx)) - current_theta;
        range = std::sqrt((std::pow(dx,2)+ std::pow(dy,2)));

        h_values[i].range=range;
        h_values[i].theta=land_theta;
        h_values[i].landmark_id = landmark[i].land_mark;
    }
   
}
void make_current_P(std::vector<std::vector<double>> F,std::vector<std::vector<double>> FT,std::vector<std::vector<double>> P_prev,std::vector<std::vector<double>> &P,std::vector<std::vector<double>> Q){
    std::vector<std::vector<double>> P_Part1(23, std::vector<double>(23, 0.0));
    std::vector<std::vector<double>> P_Part2(23, std::vector<double>(23, 0.0));
    for(int i = 0 ;i<F.size();i++){
        for(int j = 0 ; j<F[0].size();j++){
            for(int k = 0;k<F.size();k++){
                P_Part1[i][j]+= F[i][k] * P_prev[k][j];
            }
        }
    }

    for(int i = 0 ;i<P_Part1.size();i++){
        for(int j = 0 ; j<P_Part1[0].size();j++){
            for(int k = 0;k<P_Part1.size();k++){
                P_Part2[i][j]+= P_Part1[i][k] * FT[k][j];
            }
        }
    }
    for(int i = 0 ;i<P_Part2.size();i++){
        for(int j = 0; j <P_Part2[0].size();j++){
            P[i][j] = P_Part2[i][j]+Q[i][j];
        }
    }


}


std::vector<std::vector<double>> compute_s(std::vector<std::vector<double>> H,std::vector<std::vector<double>> HT,std::vector<std::vector<double>> P){
    std::vector<std::vector<double>> S(2, std::vector<double>(2, 0.0));
    std::vector<std::vector<double>> H1(2, std::vector<double>(23, 0.0));
    std::vector<std::vector<double>> H2(23, std::vector<double>(2, 0.0));
    std::vector<std::vector<double>> R = {
        {0.05,0},
        {0,0.05}
    };
    


    for(int i = 0;i<2;i++){
        for(int j=0 ;j<23;j++){
            for(int k = 0 ; k<23 ; k++){
                H1[i][j]+= H[i][k] * P[k][j];
            }
        }
    }
    for(int i = 0;i<2;i++){
        for(int j=0 ;j<2;j++){
            for(int k = 0 ; k<23 ; k++){
                H2[i][j]+= H1[i][k] * HT[k][j];
            }
        }
    }
    for(int i = 0;i<2;i++){
        for(int j=0 ;j<2;j++){
            S[i][j]= H2[i][j] + R[i][j];
        }
    }
    return S;

}
bool compute_s_inverse(std::vector<std::vector<double>> S,std::vector<std::vector<double>> &S_inverse){
 
    double a = S[0][0];
    double b = S[0][1];
    double c = S[1][0];
    double d = S[1][1];
    double ad = a*d;
    double bc = b*c;
    double fraction_value = ad - bc;
    S_inverse[0][0] = d;
    S_inverse[0][1] = -b;
    S_inverse[1][0] = -c;
    S_inverse[1][1] = a;
    if(std::abs(fraction_value) < 1e-9)
    {
        std::cout << "ERROR: S matrix is singular or nearly singular\n";
        return false;
    }
    for(int i = 0;i < 2;i++){
        for(int j = 0 ; j < 2 ;j++){
            S_inverse[i][j] = S_inverse[i][j] / fraction_value; 
        }
    }
    std::cout << "[ASSOCIATION] S matrix:\n";
    std::cout << "[" << S[0][0] << " " << S[0][1] << "]\n";
    std::cout << "[" << S[1][0] << " " << S[1][1] << "]\n";
    return true;

 
}
double compute_d_value(std::vector<double> y_error,std::vector<std::vector<double> > S_inverse){
    std::vector<std::vector<double>> y_error_T(1, std::vector<double>(2));
    std::vector<std::vector<double>> Part1(1, std::vector<double>(2,0.0));
    double d_value = 0.0;
    y_error_T[0][0] = y_error[0];
    y_error_T[0][1] = y_error[1];
    for(int i = 0 ;i<y_error_T.size();i++){
        for(int j = 0 ; j <2;j++){
            for(int k = 0 ;k<2;k++){
                Part1[i][j]+= y_error_T[i][k] * S_inverse[k][j];
            }
        }
    }
    double temp_value = 0.0;
    for(int i = 0 ;i<Part1.size();i++){
        for(int j = 0 ; j < 1;j++){
            for(int k = 0 ;k<2;k++){
                temp_value+= Part1[i][k] * y_error[k] ;
            }
        }
    }

    d_value=std::sqrt(temp_value);
    return d_value;

}

std::vector<std::vector<double>> compute_A(std::vector<std::vector<double>> P,std::vector<std::vector<double>> H_Gain_T){
    std::vector<std::vector<double>> A(23, std::vector<double>(2, 0.0));
    for(int i = 0 ; i < P.size();i++){
        for(int j = 0 ; j < 2;j++){
            for(int k = 0 ; k < P.size();k++){
                A[i][j] += P[i][k] * H_Gain_T[k][j];

            }
        }
    }

    return A;

}
void compute_Gain(std::vector<std::vector<double>> &K_Gain,std::vector<std::vector<double>> A,std::vector<std::vector<double> > S_Gain_inverse){
    for(int i = 0 ;i<A.size();i++){
        for(int j =0;j< S_Gain_inverse.size();j++){
            for(int k = 0 ; k < A[0].size();k++){
                K_Gain[i][j] += A[i][k] * S_Gain_inverse[k][j];
            }
        }
    }

}

void compute_V(std::vector<std::vector<double>> &sensor_error,std::vector<lidar_values> live_sensor_data,std::vector<h_pose> h_values,int chosen_landmark){

    int h_index = -1;
  
    for(int i = 0; i < h_values.size(); i++)
    {
        if(h_values[i].landmark_id == chosen_landmark)
        {
            h_index = i;
            break;
        }
    }
    if(h_index == -1)
    {
        std::cout << "ERROR: landmark not found in h_values\n";
        return;
    }

    sensor_error[0][0] = live_sensor_data[0].range - h_values[h_index].range;
    sensor_error[1][0] = live_sensor_data[0].theta - h_values[h_index].theta;
    while(sensor_error[1][0] > M_PI)
    {
        sensor_error[1][0] -= 2.0 * M_PI;
    }
    while(sensor_error[1][0] < -M_PI)
    {
        sensor_error[1][0] += 2.0 * M_PI;
    }
    std::cout << "[INNOVATION] range = "
          << sensor_error[0][0]
          << " theta = "
          << sensor_error[1][0]
          << std::endl;

}
std::vector<std::vector<double>> compute_x_update(std::vector<double> x_state,std::vector<std::vector<double>> K_Gain,std::vector<std::vector<double>> sensor_error){
    std::vector<std::vector<double>> update1(23,std::vector<double>(1, 0.0));
    std::vector<std::vector<double>> update2(23,std::vector<double>(1, 0.0));
    for(int i =0;i<K_Gain.size();i++){
        for(int j = 0 ; j < 1;j++){
            for(int k = 0 ; k < 2 ; k++){
                update1[i][j] += K_Gain[i][k] * sensor_error[k][0];
            }
        }
    }
    for(int i = 0; i < 23; i++)
    {
       update2[i][0] += update1[i][0];
    }
    return update2;

}

void compute_updated_P(std::vector<std::vector<double>>&Updated_P ,std::vector<std::vector<double>>K_Gain,std::vector<std::vector<double>> H, std::vector<std::vector<double>> P,std::vector<std::vector<double>>I){
    std::vector<std::vector<double>> KH(23,std::vector<double>(23, 0.0));
    std::vector<std::vector<double>> KH2(23,std::vector<double>(23, 0.0));
    for(int i = 0 ;i<K_Gain.size();i++){
        for(int j = 0 ;j < 23 ; j++){
            for(int k = 0; k < 2 ; k++){
                KH[i][j] += K_Gain[i][k] * H[k][j];
            }
        }
    }

     for(int i = 0 ;i<23;i++){
        for(int j = 0 ;j < 23 ; j++){
            KH2[i][j] = I[i][j] - KH[i][j];
        }
    }
     for(int i = 0 ;i<K_Gain.size();i++){
        for(int j = 0 ;j < 23 ; j++){
            for(int k = 0; k < 23 ; k++){
               Updated_P[i][j] += KH2[i][k] * P[k][j];
            }
        }
    }


}
landmark_pose new_landmark;
class ekf : public rclcpp::Node{

    public:
        std::vector<double> x_state = {
        0.0,  // x
        0.0,  // y
        0.0,  // theta

        0.0,  // landmark 1 x
        0.0,  // landmark 1 y

        0.0,  // landmark 2 x
        0.0,  // landmark 2 y

        0.0,  // landmark 3 x
        0.0,  // landmark 3 y

        0.0,  // landmark 4 x
        0.0,  // landmark 4 y

        0.0,  // landmark 5 x
        0.0,  // landmark 5 y

        0.0,  // landmark 6 x
        0.0,  // landmark 6 y

        0.0,  // landmark 7 x
        0.0,  // landmark 7 y

        0.0,  // landmark 8 x
        0.0,  // landmark 8 y

        0.0,  // landmark 9 x
        0.0,  // landmark 9 y

        0.0,  // landmark 10 x
        0.0   // landmark 10 y
    };
    std::vector<std::vector<double>> P_current =std::vector<std::vector<double>>(23, std::vector<double>(23, 0.0));
    std::vector<std::vector<double>> P_prev =std::vector<std::vector<double>>(23, std::vector<double>(23, 0.0));
    std::vector<std::vector<double>> Q  =std::vector<std::vector<double>>(23, std::vector<double>(23, 0.0));
    std::vector<std::vector<double>> I  =std::vector<std::vector<double>>(23, std::vector<double>(23, 0.0));
    std::vector<landmark_pose> landmark_history;
    std::vector<lidar_values> live_sensor_data = std::vector<lidar_values> (1);
    std::vector<h_pose> h_values = std::vector<h_pose> (10);

    std::vector<time_struc> landmark_time_info = std::vector<time_struc> (10);
    double linear_vel = 0.0;
    double ang_vel =0.0;
    std::vector<std::vector<double>> F = std::vector<std::vector<double>>(23,std::vector<double>(23,0));
    std::vector<std::vector<double>> FT = std::vector<std::vector<double>>(23,std::vector<double>(23,0));

    ekf() : Node("data_point"){
        
        scan_sub =  this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan",
            10,
            std::bind(&ekf::scancallback, this, std::placeholders::_1)


        );
        odom_sub=  this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom",
            10,
            std::bind(&ekf::odomcallback, this, std::placeholders::_1)
        );
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&ekf::run_EKF, this)
        );
        latest_lidar_range = this->create_publisher<std_msgs::msg::Float64>(
            "/latest_range",
            10
        );
        latest_lidar_theta = this->create_publisher<std_msgs::msg::Float64>(
            "/latest_theta",
            10
        );
        latest_x = this->create_publisher<std_msgs::msg::Float64>(
            "/latest_x",
            10
        );
        latest_y = this->create_publisher<std_msgs::msg::Float64>(
            "/latest_y",
            10
        );
        latest_landmark = this->create_publisher<std_msgs::msg::Int64>(
            "/latest_land",
            10
        );
    }
    private:
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr latest_lidar_range;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr latest_lidar_theta;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr latest_x;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr latest_y;
        rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr latest_landmark;
        rclcpp::TimerBase::SharedPtr timer_;

        void odomcallback(const nav_msgs::msg::Odometry msg){
            odom_sensor.x=msg.pose.pose.position.x;
            odom_sensor.y=msg.pose.pose.position.y;
            linear_vel = msg.twist.twist.linear.x;
            ang_vel = msg.twist.twist.angular.z;
            tf2::Quaternion q(
                msg.pose.pose.orientation.x,
                msg.pose.pose.orientation.y,
                msg.pose.pose.orientation.z,
                msg.pose.pose.orientation.w
                
            );
            tf2::Matrix3x3 matrix(q);
            double roll , pitch;
            matrix.getRPY(roll,pitch,odom_sensor.yaw);
        }
        int count = 0;
        bool new_measure = false;
       void scancallback(const sensor_msgs::msg::LaserScan msg)
        {
            for (size_t i = 0; i < msg.ranges.size(); i++)
            {
               if (msg.ranges[i] > 0.0 && msg.ranges[i] < 3.0)
                {
                    std::cout << "[EKF] New LiDAR measurement received\n";
                    double angle = msg.angle_min + i * msg.angle_increment;

                    float local_x = msg.ranges[i] * cos(angle);
                    float local_y = msg.ranges[i] * sin(angle);

                    float global_x =
                        odom_sensor.x +
                        local_x * cos(odom_sensor.yaw) -
                        local_y * sin(odom_sensor.yaw);

                    float global_y =
                        odom_sensor.y +
                        local_x * sin(odom_sensor.yaw) +
                        local_y * cos(odom_sensor.yaw);

                    count++;

                    live_sensor_data[0].range = msg.ranges[i];
                    live_sensor_data[0].theta = angle;

                    new_landmark.x_pose = global_x;
                    new_landmark.y_pose = global_y;
                    new_landmark.land_mark = count;

                    new_measure = true;

                    break;
                }
            }
        }
    int find_empty_landmark()
    {
        for (int i = 0; i < 10; i++)
        {
            int index = 3 + (i * 2);//make sure we exclude the first 3 vlaue thta represent the stae

            if (x_state[index] == 0.0 && x_state[index + 1] == 0.0)
            {
                return i;
            }
        }

        return -1; // no empty slot
    }
    void initialize_P(std::vector<std::vector<double>> &P) {
        P[0][0] = 0.1;
        P[1][1] = 0.1;
        P[2][2] = 0.1;

        for(int i = 3 ; i < 23 ;i++){
            P[i][i]=0.4;
        }

    }
    void initialize_I(std::vector<std::vector<double>> &I) {

        for(int i = 0 ; i < 23 ;i++){
            for(int j = 0 ; j < 23 ;j++){
                if(i == j){
                    I[i][j] = 1.0;
                }
            }
          
        }

    }
    void initialize_Q(std::vector<std::vector<double>> &Q) {
        Q[0][0] = 0.01;
        Q[1][1] = 0.01;
        Q[2][2] = 0.005;

        for(int i = 3 ; i < 23 ;i++){
            Q[i][i]=0.4;
        }

    }
     void initialize_F(std::vector<std::vector<double>> &F) {
        for(int i = 0 ; i<F.size();i++){
            for(int j = 0 ; j < F[0].size();j++){
                if(i == j){
                    F[i][j] = 1.0;
                }
            }
        }

    }
    void initialize_landmarks( std::vector<time_struc> &LT) {
        for(int i = 0 ; i < 10 ;i++){
            LT[i].land_mark_x = 0.0;
            LT[i].land_mark_y = 0.0;
            LT[i].land_mark = 0;
        }

    }
    int check_for_empty(std::vector<time_struc> &landmark){
        int count = 0;
        for(int i = 0 ; i < landmark.size();i++){
            if(landmark[i].land_mark_x == 0.0 && landmark[i].land_mark_y == 0 && landmark[i].land_mark == 0){
                count++;
            }
        }
        return count;

    }
    int data_assoiation(std::vector<double> &x_state,std::vector<time_struc> &landmark,std::vector<std::vector<double>> P,std::vector<lidar_values> live_sensor_data ,rclcpp::Time current_time){
    
    std::cout << "[ASSOCIATION] Checking landmark candidates\n";
        if (first_landmark == false){

        x_state[3] = new_landmark.x_pose;
        x_state[4] = new_landmark.y_pose;

        for(int i = 0; i < landmark.size(); i++){
            if(landmark[i].land_mark == 0){

                landmark[i].land_mark = new_landmark.land_mark;
                landmark[i].time_stamp = current_time;
                landmark[i].land_mark_x = new_landmark.x_pose;
                landmark[i].land_mark_y = new_landmark.y_pose;

                break;
                }
            }
            h_function(x_state, landmark, h_values);
            first_landmark = true;
            return new_landmark.land_mark;

    }
    
    h_function(x_state,landmark,h_values);

    int h_size = h_values.size();
    int state_size = 23;
    std::vector<d_value> d_list(10);
    for (int i = 0; i < d_list.size(); i++) {
        d_list[i].value = std::numeric_limits<double>::max(); ;
        d_list[i].landmark_id = 0;
    }
    std::vector<d_value> final_land(1);
    final_land[0].value = 0.0;
    final_land[0].landmark_id = 0;

    std::vector<double> y_error(2);
    std::vector<std::vector<double> > S_inverse(2, std::vector<double>(2, 0.0));
    std::vector<std::vector<double>> H(2, std::vector<double>(state_size, 0.0));
    std::vector<std::vector<double>> HT(state_size, std::vector<double>(2, 0.0));
    std::vector<std::vector<double>> S(2, std::vector<double>(2, 0.0));
    std::vector<std::vector<double>> R(2, std::vector<double>(2, 0.0));
    double d_values = 0.0;
    for(int i = 0 ; i < h_values.size();i++){
        if(h_values[i].landmark_id == 0){
        continue;
    }
    H=compute_H(x_state,h_values[i].landmark_id,landmark);
    HT=H_transpoe(H);
    S = compute_s(H,HT,P);
    if(!compute_s_inverse(S, S_inverse))
    {
        return -1;
    }

    double range_error = (live_sensor_data[0].range - h_values[i].range);
    double theta_error = (live_sensor_data[0].theta - h_values[i].theta);
    while(theta_error > M_PI)
    {
        theta_error-= 2.0 * M_PI;
    }
    while(theta_error < -M_PI)
    {
        theta_error += 2.0 * M_PI;
    }
    y_error[0]=range_error;
    y_error[1]=theta_error;
    //compute d_value
    d_values=compute_d_value(y_error,S_inverse);
    std::cout << "Landmark " << h_values[i].landmark_id
          << " | d = " << d_values
          << " | innovation range = " << range_error
          << " | innovation theta = " << theta_error
          << std::endl;
    d_list[i].landmark_id=h_values[i].landmark_id;
    d_list[i].value = d_values;


    }//end for loop
   
    for(int i = 0; i < d_list.size(); i++){
        std::cout << "Landmark "
        << d_list[i].landmark_id
        << " = "
        << d_list[i].value 
        << std::endl;
    }
    double min_value = std::numeric_limits<double>::max();
    int min_landmark = 0;
    
    for(int i = 0 ; i < d_list.size();i++){
        if(d_list[i].value<min_value){
            min_value = d_list[i].value;
            min_landmark = d_list[i].landmark_id;
        }
    }

    final_land[0].value = min_value;
    final_land[0].landmark_id = min_landmark;
    
    int check_landmark_value = check_for_empty(landmark);

    if (min_value < 2.45) { // this runs the chekc to see if this is a new data point or somethign the robot may have seen before
        std::cout << "[ASSOCIATION] Checking landmark candidates\n";
        return min_landmark;
    }
    else {

        if(check_landmark_value == 0){
            //check which landmark to replace 
          
           rclcpp::Time oldest_time = landmark[0].time_stamp;
            int oldest_slot = 0;
            for (int i = 1; i < landmark.size(); i++) {

                if (landmark[i].time_stamp < oldest_time) {

                    oldest_time = landmark[i].time_stamp;
                    oldest_slot = i;
                    
                }
            }
            landmark_pose history_landmark;
            history_landmark.land_mark = new_landmark.land_mark;
            history_landmark.x_pose = new_landmark.x_pose;
            history_landmark.y_pose = new_landmark.y_pose;

            landmark_history.push_back(history_landmark);
            
            x_state[3+ (oldest_slot*2)] = new_landmark.x_pose;
            x_state[(3+ (oldest_slot*2)) +1 ] = new_landmark.y_pose;

            landmark[oldest_slot].land_mark = new_landmark.land_mark;
            landmark[oldest_slot].time_stamp = current_time;
            landmark[oldest_slot].land_mark_x = new_landmark.x_pose;
            landmark[oldest_slot].land_mark_y = new_landmark.y_pose;
            min_landmark = new_landmark.land_mark;
            h_function(x_state,landmark,h_values);
            std_msgs::msg::Float64 msg_range;
            std_msgs::msg::Float64 msg_theta;
            std_msgs::msg::Float64 msg_x;
            std_msgs::msg::Float64 msg_y;
            std_msgs::msg::Int64 msg_land;

            msg_range.data = live_sensor_data[0].range;
            msg_theta.data = live_sensor_data[0].theta;
            msg_x.data = new_landmark.x_pose;
            msg_y.data = new_landmark.y_pose;
            msg_land.data = new_landmark.land_mark;

            latest_lidar_range->publish(msg_range);
            latest_lidar_theta->publish(msg_theta);
            latest_x->publish(msg_x);
            latest_y->publish(msg_y);
            latest_landmark->publish(msg_land);
                                
          
        }else{
            int empty_slot = find_empty_landmark();
            int index = 3 + (empty_slot * 2);
            int index2 = index + 1;
            x_state[index] = new_landmark.x_pose;
            x_state[index2] = new_landmark.y_pose;

            for(int i = 0 ; i < landmark.size();i++){
                if(landmark[i].land_mark == 0){
                    landmark[i].land_mark = new_landmark.land_mark;
                    landmark[i].time_stamp = current_time;
                    landmark[i].land_mark_x = new_landmark.x_pose;
                    landmark[i].land_mark_y = new_landmark.y_pose;
                    
                    break;
                }
            }
            // Update the min_landmakr and update the h_values with the new landmark values 
            min_landmark = new_landmark.land_mark;
            h_function(x_state,landmark,h_values);
        
            std_msgs::msg::Float64 msg_range;
            std_msgs::msg::Float64 msg_theta;
            std_msgs::msg::Float64 msg_x;
            std_msgs::msg::Float64 msg_y;
             std_msgs::msg::Int64 msg_land;
            msg_range.data=live_sensor_data[0].range;
            msg_theta.data=live_sensor_data[0].theta;
            msg_x.data = new_landmark.x_pose;
            msg_y.data = new_landmark.y_pose;
            msg_land.data = new_landmark.land_mark;
            latest_lidar_range->publish(msg_range);
            latest_lidar_theta->publish(msg_theta);
            latest_x->publish(msg_x);
            latest_y->publish(msg_y);
            latest_landmark->publish(msg_land);
        }
    }
    return min_landmark;
    

}
    rclcpp::Time previous_time;

    void run_EKF(){
        // Initilaizse the P matrix but onyl once
        rclcpp::Time current_time = this->now();

        if(run_once == false){
            initialize_P(P_prev);
            initialize_Q(Q);
            initialize_landmarks(landmark_time_info);
            initialize_F(F);
            initialize_I(I);
            previous_time = this->now();
            run_once = true;
        }
        double dt = (current_time - previous_time).seconds();
        previous_time = current_time;
        /*
         auto time = msg->header.stamp;
         double dt = (current_time - previous_time).seconds();
         previous_time = current_time;
         rclcpp::Time(msg->header.stamp);
        */
        
        //Step one f function
        std::cout << "[EKF] Prediction started\n";
        f_fucntion(x_state,linear_vel,ang_vel,odom_sensor.yaw,dt);
        build_F(F,linear_vel,odom_sensor.yaw,dt);
        FT = H_transpoe(F);
        make_current_P(F,FT,P_prev,P_current,Q);
        if(!new_measure){
            P_prev = P_current;
            return;
        }
        new_measure = false;

        // data assoation part
        int associated_landmark = data_assoiation(x_state,landmark_time_info,P_current,live_sensor_data,current_time);
        if(associated_landmark == -1)
        {
            P_prev = P_current;
            return;
        }
        std::cout << "[ASSOCIATION] Matched with landmark "<< associated_landmark << "\n";
        std::vector<std::vector<double>> H_Gain(2, std::vector<double>(23, 0.0));
        H_Gain = compute_H(x_state, associated_landmark, landmark_time_info);
        //Correction part (lidar)
        std::vector<std::vector<double>> H_Gain_T(23, std::vector<double>(2, 0.0));
        H_Gain_T = H_transpoe(H_Gain);
        std::vector<std::vector<double>>A_Gain(23, std::vector<double>(2, 0.0));
        A_Gain = compute_A(P_current,H_Gain_T);
        std::vector<std::vector<double>> S_Gain(2, std::vector<double>(2, 0.0));
        S_Gain = compute_s(H_Gain,H_Gain_T,P_current);
        std::vector<std::vector<double> > S_Gain_inverse(2, std::vector<double>(2, 0.0));
        //compute_s_inverse(S_Gain,S_Gain_inverse);
        if(!compute_s_inverse(S_Gain,S_Gain_inverse))
        {
            P_prev = P_current;
            return;
        }
        std::vector<std::vector<double>> K_Gain(23,std::vector<double>(2, 0.0));
        compute_Gain(K_Gain,A_Gain,S_Gain_inverse);
        //lidar_values sensor_error;
        std::vector<std::vector<double>> sensor_error(2,std::vector<double>(1, 0.0));
        compute_V(sensor_error,live_sensor_data,h_values,associated_landmark);
        std::vector<std::vector<double>> x_update(23,std::vector<double>(1, 0.0));
        x_update = compute_x_update(x_state,K_Gain,sensor_error);
        std::cout << "[MEASUREMENT] range="
          << live_sensor_data[0].range
          << " theta="
          << live_sensor_data[0].theta
          << std::endl;
        for(int i = 0; i < 23; i++)
        {
            x_state[i] += x_update[i][0];
        }
        std::cout << "[EKF] Correction completed\n";
        for(int i = 0 ; i< 10;i++){
            if(landmark_time_info[i].land_mark == 0){
                continue;
            }
            else{
                landmark_time_info[i].land_mark_x;
            }
        }
        std::cout << "[EKF] State after correction: "
          << "x=" << x_state[0]
          << " y=" << x_state[1]
          << " theta=" << x_state[2]
          << std::endl;

        //update the covariance 
        std::vector<std::vector<double>>Updated_P (23, std::vector<double>(23, 0.0));
        compute_updated_P(Updated_P,K_Gain,H_Gain,P_current,I);
        

        for(int i = 0 ;i<23;i++){
            for(int j = 0;j<23;j++){
                P_prev[i][j] = Updated_P[i][j];
            }
        }
        

        
        
    }




};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<ekf>());

    rclcpp::shutdown();

    return 0;
}