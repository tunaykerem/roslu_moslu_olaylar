#include <SFML/Window.hpp>
#include <iostream>
#include <bits/stdc++.h>
#define ii std::pair<int,int> 
using namespace std;
ii keyboard_input(){
    
    int linear_x = 0;
    int angular_z = 0;
    // while (window.isOpen()) {
        // if(!window.isOpen()){
        //     return {0,0};
        // }
        
        

        bool up = sf::Keyboard::isKeyPressed(sf::Keyboard::W);
        bool left = sf::Keyboard::isKeyPressed(sf::Keyboard::A);
        bool sag= sf::Keyboard::isKeyPressed(sf::Keyboard::D);
        bool down= sf::Keyboard::isKeyPressed(sf::Keyboard::S);
        if (up)
            linear_x += 1;
        if (down)
            linear_x -= 1;
        if (left)
            angular_z += -1;
        if (sag)
            angular_z += 1;
        if (up && left)
            std::cout << "W ve A birlikte basili!\n";
        else if(up and down)
            std::cout<<"asagi ve yukari birlikte basma!\n";
        else if (down && sag)
            std::cout << "S ve D birlikte basili!\n";
        else if (up and sag)
            std::cout << "W ve D birlikte basili!\n";
        else if (down and left)
            std::cout << "S ve A birlikte basili!\n";
        else if (up)
            std::cout << "W basili!\n";
        else if (down)
            std::cout << "S basili!\n";
        else if (left)
            std::cout << "A basili!\n";
        else if (sag)
            std::cout << "D basili!\n";
        
    //}
    return {linear_x,angular_z};
}
int main(){

    // sf::Window window(sf::VideoMode(800, 600), "Tuş Kontrolü");
    // while (window.isOpen()){
    //     sf::Event event;
    //     while (window.pollEvent(event)) {
    //         if (event.type == sf::Event::Closed)
    //             window.close();
    //     }
    //     auto key_input = keyboard_input();  
    //     cout<<key_input.first<<" "<<key_input.second<<endl;
    //     usleep(100000); // 100ms bekle
    // }
    cout<<"basladi"<<endl;
        
    
}
