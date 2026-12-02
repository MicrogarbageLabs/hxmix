#include <stdio.h>
#include <math.h>
#include <stdint.h>
static int16_t q14(double w){double r=w*16384.0;return (int16_t)(r<0?-floor(-r+0.5):floor(r+0.5));}
int main(void){
  printf("static const int16_t CR_W0[256] = {");
  for(int i=0;i<256;i++){double t=i/256.0,t2=t*t,t3=t2*t; printf("%s%d,", i%16?"":"\n    ", q14((-t3+2*t2-t)/2));}
  printf("\n};\nstatic const int16_t CR_W1[256] = {");
  for(int i=0;i<256;i++){double t=i/256.0,t2=t*t,t3=t2*t; printf("%s%d,", i%16?"":"\n    ", q14((3*t3-5*t2+2)/2));}
  printf("\n};\nstatic const uint16_t EXP2[256] = {");
  for(int i=0;i<256;i++) printf("%s%u,", i%12?"":"\n    ", (unsigned)(uint16_t)floor(32768.0*pow(2.0,i/256.0)+0.5));
  printf("\n};\n");
}
