#include "ros_ramp.h"
#include <assert.h>
#include <stdio.h>
int main(void){
 float x=0,y=0,z=0,k=.178f;
 const float targets[][3]={{.5f,0,0},{-.5f,0,0},{.5f,.5f,3},{-.5f,-.5f,-3},{0,0,0}};
 for(unsigned j=0;j<5;j++) {
  for(unsigned i=0;i<3000;i++) {
   float px=x,py=y,pz=z;
   r3_ros_ramp(&x,&y,&z,targets[j][0],targets[j][1],targets[j][2],k);
   float dx=x-px,dy=y-py,dz=z-pz;
   assert(sqrtf(dx*dx+dy*dy)<=.003001f);
   assert(fabsf(dz)<=.008001f);
   assert(fabsf(dx)+fabsf(dy)+fabsf(k*dz)<=.004001f);
   assert((targets[j][0]-px)*(targets[j][0]-x)>=-.000001f);
   assert((targets[j][1]-py)*(targets[j][1]-y)>=-.000001f);
   assert((targets[j][2]-pz)*(targets[j][2]-z)>=-.000001f);
  }
  assert(fabsf(x-targets[j][0])<.00001f&&fabsf(y-targets[j][1])<.00001f&&fabsf(z-targets[j][2])<.00001f);
 }
 x=y=z=0;for(int i=0;i<33;i++)r3_ros_ramp(&x,&y,&z,.1f,0,0,k);
 assert(x<.1f);r3_ros_ramp(&x,&y,&z,.1f,0,0,k);assert(fabsf(x-.1f)<.000001f);
 puts("PASS: acceleration/deceleration, reversal, mixed axes, wheel acceleration bound and no overshoot; 0.1m/s in 0.34s");
}
