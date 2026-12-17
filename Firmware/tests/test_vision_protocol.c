#include "vision_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do {assert(x);++checks;}while(0)
static unsigned feed(VisionProtocol *p,const char *line,uint32_t tick,VisionEvent *e)
{
  unsigned count=0U;
  while(*line) if(VisionProtocol_Feed(p,(uint8_t)*line++,tick,e)) ++count;
  return count;
}
int main(void)
{
  VisionProtocol p;VisionEvent event;unsigned i;
  static const char *const invalid[]={"boot XY,400,105\n","XY,640,105\n","XY,400,360\n",
    "XY,-1,105\n","XY,400,-1\n","XY,-2,-2\n","XY,,105\n","XY,400,\n",
    "XY,400,105,1\n","XY,400.0,105\n","XY,+400,105\n","XY,400,105 \n",
    " XY,400,105\n","XY,9999999999999999999999,105\n","123123\n"};
  VisionProtocol_Init(&p);
  CHECK(feed(&p,"XY,400,105",10U,&event)==0U);
  CHECK(feed(&p,"\n",12U,&event)==1U);
  CHECK(event.type==VISION_XY && event.x==400 && event.y==105 && event.tick==10U && event.camera_report);
  CHECK(feed(&p,"XY,0,0\n",20U,&event)==1U && event.x==0 && event.y==0);
  CHECK(feed(&p,"XY,639,359\r\n",30U,&event)==1U && event.x==639 && event.y==359);
  CHECK(feed(&p,"XY,-1,-1\n",40U,&event)==1U && event.type==VISION_LOST && event.camera_report);
  for(i=0U;i<sizeof(invalid)/sizeof(invalid[0]);++i) CHECK(feed(&p,invalid[i],50U,&event)==0U);
  CHECK(feed(&p,"XY,400,105\nXY,-1,-1\nXY,410,110\n",60U,&event)==3U);
  CHECK(event.type==VISION_XY && event.x==410 && event.y==110);
  for(i=0U;i<100U;++i) CHECK(!VisionProtocol_Feed(&p,'X',70U,&event));
  CHECK(feed(&p,"XY,400,105\n",71U,&event)==0U);
  CHECK(feed(&p,"XY,400,105\n",72U,&event)==1U);
  CHECK(feed(&p,"XY,4",100U,&event)==0U);
  CHECK(feed(&p,"00,105\n",201U,&event)==0U);
  CHECK(feed(&p,"XY,400,105\n",202U,&event)==1U);
  VisionProtocol_DiscardPartial(&p);
  CHECK(feed(&p,"XY,400,105\n",203U,&event)==0U);
  CHECK(feed(&p,"XY,400,105\n",204U,&event)==1U);
  VisionProtocol_Init(&p);
  CHECK(feed(&p,"XY,400,",0xfffffff0U,&event)==0U);
  CHECK(feed(&p,"105\n",10U,&event)==1U && event.tick==0xfffffff0U);
  {
    FILE *wire=fopen("tests/output/camera-wire.txt","rb");int byte;unsigned decoded=0U;
    const int16_t expected[4][2]={{500,200},{-1,-1},{-1,-1},{400,105}};
    CHECK(wire!=NULL);VisionProtocol_Init(&p);
    while((byte=fgetc(wire))!=EOF) if(VisionProtocol_Feed(&p,(uint8_t)byte,100U,&event)) {
      CHECK(decoded<4U && event.target==(decoded<2U?VISION_TARGET_LID:VISION_TARGET_BOX) && event.x==expected[decoded][0] && event.y==expected[decoded][1]);++decoded;
    }
    fclose(wire);CHECK(decoded==4U);
  }
  printf("PASS: %u parser assertions; strict LF framing, ranges, noise, overflow, gap recovery and actual camera wire.\n",checks);
  return 0;
}
