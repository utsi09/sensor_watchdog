#include "shared_memory.hpp"
#include <cstring>


int main(){
    for(int i=0; i<SENSOR_NUM; i++){
        shared_memory sh(sensor_list[i]);
        const char* my_msg= "yesir";
        memcpy(sh.shm, my_msg, strlen(my_msg)+1);
    }
    
    sleep(10);
    
    return 0;
}