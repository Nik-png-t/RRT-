#include "algorithm.hpp"
#include <matplotlibcpp.h>
using namespace matplotlibcpp;

RRT::RRT(){
    srand((unsigned) time(NULL));

    // parameters
    map_size.x = 100;
    map_size.y = 100;

    start_point.x = 0;
    start_point.y = 0;

    end_point.x = 99;
    end_point.y = 99;

    max_point_radius = 4;
    end_point_radius = 8;
    neighborhood_radius = 30;
    times = 2000;

    points.push_back(start_point);
    point_links[start_point.x+start_point.y*map_size.x] = 1;
    point_costs[start_point.x+start_point.y*map_size.x] = 0;
    //points.push_back(end_point);
    point_links[end_point.x+end_point.y*map_size.x] = start_point.x+start_point.y*map_size.x;
    vector<vector<int>> map_obstacle_(map_size.y, vector<int>(map_size.x));
    map_obstacle = map_obstacle_;
    read_map_from_file("../maps/test_map.txt");
    draw_map(map_obstacle);
    second_edition();
    show_obstacle();
    show_road();
    show();
    show_obstacle();
    show_result();
    show();
}

void RRT::minimize_trajectory(){
    
}

void RRT::show_road(){
    vector<int> x, y;
    int a;
    x.push_back(start_point.x);
    y.push_back(start_point.y);
    plot(x, y, "o");
    x.clear();y.clear();
    for (int i = 1; i < points.size(); i++){
        x.push_back(points[i].x);
        y.push_back(points[i].y);
        plot(x, y, "o");
        a = point_links[points[i].x + points[i].y *map_size.x];
        x.push_back(a%int(map_size.x));
        y.push_back(a/map_size.x);
        plot(x, y);
        x.clear();y.clear();
    }
}

void RRT::show_result(){
    vector<int> x, y;
    int a, b, c;
    x.push_back(end_point.x);
    y.push_back(end_point.y);
    //x.push_back(new_point.x);
    //y.push_back(new_point.y);
    a = end_point.x + end_point.y * map_size.x;
    while(b != start_point.x || c != start_point.y){
        a = point_links[a];
        b = a%int(map_size.x);
        c = a/int(map_size.x);
        x.push_back(b);
        y.push_back(c);
    }
    plot(x, y);
    plot(x, y, "o");
}

void RRT::show_obstacle(){
    vector<int> x, y;
    for (int i = 0; i < map_size.y; i++){
        for (int j = 0; j < map_size.x; j++){
            if (map_obstacle[i][j]){
                x.push_back(j);
                y.push_back(i);
            }
        }
    }
    plot(x, y, "o");
}

void RRT::first_edition(){
    int a, h, distance, timer, i = 0;
    double r;
    bool is_obstacle;
    while (i < times){
        cout << 3 << endl;
        // рандомная точка в пределах карты
        random_point.x = rand()%int(map_size.x);
        random_point.y = rand()%int(map_size.y);
        // находим ближайшую точку к рандомной
        nearest_point(random_point, near_random_point);
        // находим угол между точками
        is_obstacle = true;
        timer = 5;
        while (is_obstacle && timer > 0){
            cout << 2 << endl;
            // рандомим дистанцию от ближайшей до новой
            distance = 4 + rand()%max_point_radius;
            // находим растояние от рандомной точки до ближайшей к рандомной
            r = sqrt(pow(random_point.x-near_random_point.x, 2) + pow(random_point.y-near_random_point.y, 2));
            // находим Y координату у новой точки
            h = round((distance * (random_point.y - near_random_point.y))/r);
            // находим X координату у новой точки
            a = round((distance * (random_point.x - near_random_point.x))/r);
            new_point.x = near_random_point.x + a;
            new_point.y = near_random_point.y + h;
            is_obstacle =  false;
            if (!(new_point.x >= 0 && new_point.y >= 0 && new_point.x < map_size.x && new_point.y < map_size.y && \
                !is_obstacle_on_road(near_random_point, new_point) && !point_links[new_point.x + new_point.y *map_size.x])){
                    is_obstacle = true;
                }
            cout << 4 << endl;
            timer--;
        }
        if (timer > 0){
            cout  << 1 << endl;
            point_links[new_point.x + new_point.y*map_size.x] = near_random_point.x + near_random_point.y * map_size.x;
            points.push_back(new_point);
            i++;

            if (new_point.x < end_point_radius+end_point.x and new_point.y < end_point_radius+end_point.y \
                and new_point.x > end_point.x-end_point_radius and new_point.y > end_point.y-end_point_radius){
                    cout << "Find a way !!" << endl;
                    break;
                }
        }
    }
    cout << points.size() << endl;
}

void RRT::second_edition(){
    int a, h, distance;
    double r;
    bool is_find_a_way = false;
    for (int i = 0; i < times;){
        cout << 3 << endl;
        // рандомная точка в пределах карты
        random_point.x = rand()%int(map_size.x);
        random_point.y = rand()%int(map_size.y);
        // находим ближайшую точку к рандомной
        nearest_point(random_point, near_random_point);
        // находим угол между точками
        for (int timer = 2; 0 < timer; timer--){
            cout << 2 << endl;
            // рандомим дистанцию от ближайшей до новой
            distance = 4 + rand()%max_point_radius;
            // находим растояние от рандомной точки до ближайшей к рандомной
            r = sqrt(pow(random_point.x-near_random_point.x, 2) + pow(random_point.y-near_random_point.y, 2));
            // находим Y координату у новой точки
            h = round((distance * (random_point.y - near_random_point.y))/r);
            // находим X координату у новой точки
            a = round((distance * (random_point.x - near_random_point.x))/r);
            new_point.x = near_random_point.x + a;
            new_point.y = near_random_point.y + h;
            //
            if (!(new_point.x >= 0 && new_point.y >= 0 && new_point.x < map_size.x && new_point.y < map_size.y && \
                !is_obstacle_on_road(near_random_point, new_point) && !point_links[new_point.x + new_point.y *map_size.x])){
                cout << "8" << endl;
                continue;
            }
            neighborhood_points.clear();
            find_neighborhood_point(new_point, neighborhood_points);
            cout << 5 << endl;
            if (!neighborhood_points.size()){
                cout << "9" << endl;
                continue;
            }
            double min_cost = -1;
            for (int j = 0; j < neighborhood_points.size(); j++){
                double lenght = sqrt(pow(neighborhood_points[j].x-new_point.x, 2) + pow(neighborhood_points[j].y-new_point.y, 2));
                double cost = lenght + point_costs[neighborhood_points[j].x+neighborhood_points[j].y*map_size.x];
                if (cost < min_cost || min_cost == -1){
                    near_random_point.x = neighborhood_points[j].x;
                    near_random_point.y = neighborhood_points[j].y;
                    min_cost = cost;
                }
            }
            for (int j = 0; j < neighborhood_points.size(); j++){
                if (near_random_point.x == neighborhood_points[j].x && near_random_point.y == neighborhood_points[j].y){
                    continue;
                }
                double lenght = sqrt(pow(neighborhood_points[j].x-new_point.x, 2) + pow(neighborhood_points[j].y-new_point.y, 2));
                double last_cost = point_costs[neighborhood_points[j].x+neighborhood_points[j].y*map_size.x];
                double new_cost = min_cost + lenght;
                if (new_cost < last_cost){
                    point_links[neighborhood_points[j].x+neighborhood_points[j].y*map_size.x] = new_point.x + new_point.y*map_size.x;
                    point_costs[neighborhood_points[j].x+neighborhood_points[j].y*map_size.x] = new_cost;
                }
                
            }
            cout << 1 << endl;
            point_links[new_point.x + new_point.y*map_size.x] = near_random_point.x + near_random_point.y * map_size.x;
            point_costs[new_point.x + new_point.y*map_size.x] = min_cost;
            points.push_back(new_point);
            i++;
            //show_obstacle();
            //show_road();
            //show();

            if (new_point.x < end_point_radius+end_point.x and new_point.y < end_point_radius+end_point.y \
                and new_point.x > end_point.x-end_point_radius and new_point.y > end_point.y-end_point_radius){
                    point_links[end_point.x+end_point.y*map_size.x] = new_point.x+new_point.y*map_size.x;
                    cout << "Find a way !!" << endl;
                    is_find_a_way = true;
                }
            
            cout << 4 << endl;
            break;
        }
        if (is_find_a_way){
            //break;
        }
    }
    cout << points.size() << endl;
}

bool RRT::is_obstacle_on_road(const PointXYZ & main_point, const PointXYZ & point){
    double r = sqrt(pow(main_point.x-point.x, 2) + pow(main_point.y-point.y, 2));
            
    for (double i = 0; i <= r+0.3;i+=0.1){
        int a = round((i * (point.x-main_point.x))/r + main_point.x);
        int h = round((i * (point.y-main_point.y))/r + main_point.y);
        if (map_obstacle[h][a]){
            return true;
        }
    }
    return false;
}

void RRT::nearest_point(const PointXYZ &main_point, PointXYZ &returned_nearest_point){
    int r_min = -1, count = 0;
    for (int i=0; i < points.size(); i++){
        int r = sqrt(pow(main_point.x-points[i].x, 2) + pow(main_point.y-points[i].y, 2));
        if (r < r_min || r_min == -1){
            r_min = r;
            count  = i;
        }
    }
    returned_nearest_point.x = points[count].x;
    returned_nearest_point.y = points[count].y;
}

void RRT::find_neighborhood_point(const PointXYZ &main_point, vector<PointXYZ> &neighborhood_points){
    cout << 6 << endl;
    for (int i=0; i < points.size(); i++){
        if (points[i].x == main_point.x && points[i].y == main_point.y){
            continue;
        }
        int r = sqrt(pow(main_point.x-points[i].x, 2) + pow(main_point.y-points[i].y, 2));
        if (r <= neighborhood_radius && !is_obstacle_on_road(points[i], main_point)){
            neighborhood_points.push_back(points[i]);
        }
    }
}

void RRT::read_map_from_file(string name){
    ifstream file(name);
    char buf;
    if (file.is_open())
    {
        for (int i = 0; i < map_size.y; i++){
            for (int j = 0; j < map_size.x; j++){
                file >> buf;
                map_obstacle[i][j] = (int)(buf - '0');
            }
            cout << endl;
        }
    }
    file.close();
}

void RRT::draw_map(const vector<vector<int>> &map){
    for (int i = 0; i < map_size.y; i++){
        for (int j = 0; j < map_size.x; j++){
            cout << map[i][j] << " ";
        }
        cout << endl;
    }
}