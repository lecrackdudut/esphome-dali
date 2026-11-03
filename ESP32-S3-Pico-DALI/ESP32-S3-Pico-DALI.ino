#include "WS_DALI.h"
#include "WS_WIFI.h"
void setup() {
  WIFI_Init();
  printf("The WIFI initialization is complete!\r\n");

  DALI_Init();
  printf("DALI device scan is complete.\r\n");
}
uint32_t Time_count=0;
uint32_t Time=0;
void loop() {
  WIFI_Loop();
  if(DALI_Loop && DALI_NUM){
    Time_count++;
    if(Time_count == 1)
    {
      Time_count = 0;
      Time ++;
      if(Time > 300){
        Time = 0;
      }
      setBrightness(Time%4 +1,Time/4);
    }
  }
  vTaskDelay(pdMS_TO_TICKS(2));
}
