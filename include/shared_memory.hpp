#pragma once
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <string>
#include <stdlib.h>
#include <stdio.h>
#include <iostream>
#include <stdexcept>


#define N_MB 4
#define SHM_MEM_SIZE (1024 * 1024 * N_MB)

#define SENSOR_NUM 7

std::string sensor_list[SENSOR_NUM] = {
    "FRONT_LIDAR", "REAR_LIDAR", "LEFT_LIDAR", "RIGHT_LIDAR",
    "GNSS", "OBU", "CAN"
};

class shared_memory{
    public:
        shared_memory(std::string name){
            this_mem_name = "/" + name;
            shm_fd = shm_open(this_mem_name.c_str(), O_CREAT | O_RDWR, 0666); 
            if(shm_fd == -1){
                throw std::runtime_error("shm open error");
            }
            if(ftruncate(shm_fd, SHM_MEM_SIZE) == -1){
                throw std::runtime_error("ftruncate");
            }
            shm = mmap(NULL, SHM_MEM_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
            if(shm == MAP_FAILED){
                throw std::runtime_error("mmap error");
            }
            snprintf((char*)shm, SHM_MEM_SIZE, "this is my shm | pid is %d", getpid());
            std::cout << "this process write " << (char*)shm << '\n';
        }

        ~shared_memory(){
            munmap(shm, SHM_MEM_SIZE);
            close(shm_fd);
            shm_unlink(this_mem_name.c_str());
        }

        void* shm;
    private:
        int shm_fd = -1;
        std::string this_mem_name;
        
};