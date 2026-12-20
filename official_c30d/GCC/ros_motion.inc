/* ROS body velocities: mm/s, mm/s, mrad/s. Called only by 100 Hz task. */
void bench_poll(uint32_t now) {
 char cmd[96];long v[5];int n;
 if(ready) {
  taskENTER_CRITICAL();memcpy(cmd,(const void*)line,sizeof(cmd));ready=0;taskEXIT_CRITICAL();
  if(strcmp(cmd,"!STOP")==0)stop();
  else if(strncmp(cmd,"!UI,",4)==0) {
   /* UI messages never change motion state or renew last_rx. */
   n=numbers(cmd+4,v,5);
   if(n==5)r3_display_update(v[0],v[1],v[2],v[3],v[4],now);
  }
  else if(strncmp(cmd,"!CMD,",5)==0) {
   n=numbers(cmd+5,v,3);
   if(n!=3||v[0]<-500||v[0]>500||v[1]<-500||v[1]>500||
      v[2]<-3000||v[2]>3000||!EN||Voltage<10||Flag_Stop||
      SysVal.Time_count<CONTROL_DELAY)stop();
   else if(v[0]==0&&v[1]==0&&v[2]==0)stop();
   else {
    Move_X=v[0]/1000.0f;Move_Y=v[1]/1000.0f;Move_Z=v[2]/1000.0f;
    bench_active=1;bench_mode=1;last_rx=now;
   }
  } else stop();
 }
 if(!EN||Voltage<10||Flag_Stop||SysVal.Time_count<CONTROL_DELAY||
    (bench_active&&(uint32_t)(now-last_rx)>=300u))stop();
 if(bench_active)Drive_Motor(Move_X,Move_Y,Move_Z);
}
