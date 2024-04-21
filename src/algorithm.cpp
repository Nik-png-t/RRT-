#include "algorithm.hpp"

/*
rostopic pub /vehicle/rrt_end_position geometry_msgs/PoseStamped "header:
  seq: 0
  stamp:
    secs: 0
    nsecs: 0
  frame_id: ''
pose:
  position:
    x: 100.0
    y: 100.0
    z: 3.0
  orientation:
    x: 0.0
    y: 0.0
    z: 0.0
    w: 0.0" 
*/


RRT::RRT(ros::NodeHandle nh){
    srand((unsigned) time(NULL));
    n = nh;

    // parameters
    max_point_radius = 4;
    end_point_radius = 8;
    neighborhood_radius = 30;
    times = 50;

    markers.type = visualization_msgs::Marker::CUBE_LIST;
    markers.action = visualization_msgs::Marker::ADD;
    markers.header.frame_id = "map";
    markers.pose.orientation.w = 0;
    markers.pose.orientation.x = 0;
    markers.pose.orientation.y = 0;
    markers.pose.orientation.z = 0;
    markers.scale.x = 1.0;
    markers.scale.y = 1.0;
    markers.scale.z = 1.0;
    markers.color.a = 1.0f;
    
    
    points.push_back(start_point);
    point_links[start_point.x+start_point.y*map_size.x + start_point.z*map_size.x*map_size.y] = 1;
    point_costs[start_point.x+start_point.y*map_size.x + start_point.z*map_size.x*map_size.y] = 0;
    point_links[end_point.x+end_point.y*map_size.x+end_point.z*map_size.x*map_size.y] = start_point.x+start_point.y*map_size.x+start_point.z*map_size.x*map_size.y;
    
    

    read_map_from_file("../maps/map1.txt");
    rosNodeInit();
}

void RRT::rosNodeInit(){
    desired_position_pub = n.advertise<geometry_msgs::PoseStamped>("/vehicle/rrt_desired_position", 1);
    visualization_pub = n.advertise<visualization_msgs::Marker>("visualization_marker", 1);
    local_position_sub = n.subscribe<geometry_msgs::PoseStamped>("mavros/local_position/pose", 1, &RRT::local_position_callback, this);
    end_position_sub = n.subscribe<geometry_msgs::PoseStamped>("/vehicle/rrt_end_position", 1, &RRT::end_position_callback, this);
}

void RRT::update(){
    algorithm();
    show_obstacle();
    show_result();
}

void RRT::local_position_callback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    start_point.x = msg->pose.position.x;
    start_point.y = msg->pose.position.y;
    start_point.z = msg->pose.position.z;
}

void RRT::end_position_callback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    if (end_point.x != msg->pose.position.x || end_point.y != msg->pose.position.y || end_point.z != msg->pose.position.z){
        end_point.x = msg->pose.position.x;
        end_point.y = msg->pose.position.y;
        end_point.z = msg->pose.position.z;
        update();
    }
}

void RRT::show_result(){
    markers.points.clear();
    geometry_msgs::Point p;
    markers.id = 0;
    markers.color.b = 1.0;
    markers.color.r = 1.0;
    markers.color.g = 1.0;
    p.x = end_point.x;
    p.y = end_point.y;
    p.z = end_point.z;
    markers.points.push_back(p);
    int a = end_point.x + end_point.y * map_size.x + end_point.z*map_size.x*map_size.y;
    while(p.x != start_point.x || p.y != start_point.y || p.z != start_point.z){
        a = point_links[a];
        p.x = a%int(map_size.x);
        p.y = a/int(map_size.x)%int(map_size.y);
        p.z = a/int(map_size.x * map_size.y);
        markers.points.push_back(p);
    }
    visualization_pub.publish(markers);
}

void RRT::show_obstacle(){
    markers.points.clear();
    geometry_msgs::Point p;
    markers.id = 1;
    markers.color.b = 1.0;
    markers.color.r = 0.0;
    markers.color.g = 0.0;
    for (int i = 0; i < map_size.z; i++){
        for (int j = 0; j < map_size.y; j++){
            for (int k = 0; k < map_size.x; k++){
                if (map_obstacle[i][j][k]){
                    p.x = k;
                    p.y = j;
                    p.z = i;
                    markers.points.push_back(p);
                }
            }
        }
    }
    visualization_pub.publish(markers);
}

void RRT::algorithm(){
    int a, b, c, distance;
    double r;
    for (int i = 0; i < times;){
        cout << 3 << endl;
        // рандомная точка в пределах карты
        random_point.x = rand()%int(map_size.x);
        random_point.y = rand()%int(map_size.y);
        random_point.z = rand()%int(map_size.z);
        // находим ближайшую точку к рандомной
        nearest_point(random_point, near_random_point); 
        // находим угол между точками
        for (int timer = 2; 0 < timer; timer--){
            cout << 2 << endl;
            // рандомим дистанцию от ближайшей до новой
            distance = 4 + rand()%max_point_radius;
            // находим растояние от рандомной точки до ближайшей к рандомной
            r = sqrt(pow(random_point.x-near_random_point.x, 2) + pow(random_point.y-near_random_point.y, 2) + pow(random_point.z-near_random_point.z, 2));
            // находим XYZ координаты у новой точки
            new_point.x = near_random_point.x + round((distance * (random_point.x - near_random_point.x))/r);
            new_point.y = near_random_point.y + round((distance * (random_point.y - near_random_point.y))/r);
            new_point.z = near_random_point.z + round((distance * (random_point.z - near_random_point.z))/r);
            int new_position = new_point.x + new_point.y *map_size.x + new_point.z *map_size.x*map_size.y;
            //
            if (!(new_point.x >= 0 && new_point.y >= 0 && new_point.z >= 0 && new_point.x < map_size.x && new_point.y < map_size.y && new_point.z < map_size.z && \
                !is_obstacle_on_road(near_random_point, new_point) && !point_links[new_position])){
                cout << "8" << endl;
                continue;
            }
            
            find_neighborhood_point(new_point, neighborhood_points);
            cout << 5 << endl;
            if (!neighborhood_points.size()){
                cout << "9" << endl;
                continue;
            }
            int position;
            double min_cost = -1;
            for (int j = 0; j < neighborhood_points.size(); j++){
                double lenght = sqrt(pow(neighborhood_points[j].x-new_point.x, 2) + pow(neighborhood_points[j].y-new_point.y, 2) + pow(neighborhood_points[i].z-new_point.z, 2));
                double cost = lenght + point_costs[neighborhood_points[j].x+neighborhood_points[j].y*map_size.x + neighborhood_points[j].z*map_size.x*map_size.y];
                if (cost < min_cost || min_cost == -1){
                    near_random_point.x = neighborhood_points[j].x;
                    near_random_point.y = neighborhood_points[j].y;
                    near_random_point.z = neighborhood_points[j].z;
                    min_cost = cost;
                }
            }
            for (int j = 0; j < neighborhood_points.size(); j++){
                if (near_random_point.x == neighborhood_points[j].x && near_random_point.y == neighborhood_points[j].y && near_random_point.z == neighborhood_points[j].z){
                    continue;
                }
                position = neighborhood_points[j].x+neighborhood_points[j].y*map_size.x+neighborhood_points[j].z*map_size.x*map_size.y;
                double lenght = sqrt(pow(neighborhood_points[j].x-new_point.x, 2) + pow(neighborhood_points[j].y-new_point.y, 2) + pow(neighborhood_points[j].z-new_point.z, 2));
                double last_cost = point_costs[position];
                double new_cost = min_cost + lenght;
                if (new_cost < last_cost){
                    point_links[position] = new_position;
                    point_costs[position] = new_cost;
                }
                
            }
            cout << 1 << endl;
            point_links[new_position] = near_random_point.x + near_random_point.y * map_size.x + near_random_point.z * map_size.x * map_size.y;
            point_costs[new_position] = min_cost;
            points.push_back(new_point);
            i++;

            if (new_point.x < end_point_radius+end_point.x && new_point.y < end_point_radius+end_point.y && new_point.z < end_point_radius+end_point.z &&\
                new_point.x > end_point.x-end_point_radius && new_point.y > end_point.y-end_point_radius && new_point.z > -end_point_radius+end_point.z){
                    point_links[end_point.x+end_point.y*map_size.x+end_point.z*map_size.x*map_size.y] = new_point.x+new_point.y*map_size.x+new_point.z*map_size.x*map_size.y;
                }
            
            cout << 4 << endl;
            break;
        }
    }
    cout << points.size() << endl;
}

bool RRT::is_obstacle_on_road(const PointXYZ & main_point, const PointXYZ & point){
    double r = sqrt(pow(main_point.x-point.x, 2) + pow(main_point.y-point.y, 2) + pow(main_point.z-point.z, 2));
    int a, b, c;    
    for (double i = 0; i <= r+0.3;i+=0.1){
        a = round((i * (point.x-main_point.x))/r + main_point.x);
        b = round((i * (point.y-main_point.y))/r + main_point.y);
        c = round((i * (point.z-main_point.z))/r + main_point.z);
        if (map_obstacle[c][b][a]){
            return true;
        }
    }
    return false;
}

void RRT::nearest_point(const PointXYZ &main_point, PointXYZ &returned_nearest_point){

    int r_min = -1, count = 0;
    for (int i=0; i < points.size(); i++){
        int r = sqrt(pow(main_point.x-points[i].x, 2) + pow(main_point.y-points[i].y, 2) + pow(main_point.z-points[i].z, 2));
        if (r < r_min || r_min == -1){
            r_min = r;
            count = i;
        }
    }
    returned_nearest_point.x = points[count].x;
    returned_nearest_point.y = points[count].y;
    returned_nearest_point.z = points[count].z;
}

void RRT::find_neighborhood_point(const PointXYZ &main_point, vector<PointXYZ> &neighborhood_points){
    neighborhood_points.clear();
    cout << 6 << endl;
    for (int i=0; i < points.size(); i++){
        if (points[i].x == main_point.x && points[i].y == main_point.y && points[i].z == main_point.z){
            continue;
        }
        int r = sqrt(pow(main_point.x-points[i].x, 2) + pow(main_point.y-points[i].y, 2) + pow(main_point.z-points[i].z, 2));
        if (r <= neighborhood_radius && !is_obstacle_on_road(points[i], main_point)){
            neighborhood_points.push_back(points[i]);
        }
    }
}

void RRT::read_map_from_file(string name){
    ifstream file(name);
    
    if (file.is_open()){
        file >> map_size.x >> map_size.y >> map_size.z;
        vector<vector<vector<int>>> map_obstacle_(map_size.z, vector<vector<int>>(map_size.y, vector<int>(map_size.x)));
        map_obstacle = map_obstacle_;

        for (int i = 0; i < map_size.z; i++){
            for (int j = 0; j < map_size.y; j++){
                for (int k = 0; k < map_size.x; k++){
                    file >> map_obstacle[i][j][k];
                }
            }
        }
    }
    file.close();
}