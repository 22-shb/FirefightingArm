#include "vision_protocol.h"
#include <string.h>

void VisionProtocol_Init(VisionProtocol *p) {(void)memset(p,0,sizeof(*p));}
void VisionProtocol_DiscardPartial(VisionProtocol *p)
{p->used=0U;p->discard=true;p->have_byte=false;}

static bool integer(const uint8_t *line,uint8_t end,uint8_t *offset,int16_t *value)
{
  uint16_t result=0U;
  bool negative=false;
  uint8_t start;
  if(*offset<end && line[*offset]=='-') {negative=true;++*offset;}
  start=*offset;
  while(*offset<end && line[*offset]>='0' && line[*offset]<='9') {
    result=(uint16_t)(result*10U+(uint16_t)(line[*offset]-'0'));
    /* Reject before the next multiply can overflow; coordinates max 639. */
    if(result>VISION_FRAME_WIDTH) return false;
    ++*offset;
  }
  if(*offset==start) return false;
  *value=negative?-(int16_t)result:(int16_t)result;
  return true;
}

static bool decode(VisionProtocol *p,VisionEvent *event)
{
  uint8_t end=p->used,offset=3U;
  int16_t x,y;
  if(end>0U && p->line[end-1U]=='\r') --end;
  if(end<6U || p->line[2]!=',') return false;
  if(p->line[0]=='L' && p->line[1]=='1') event->target=VISION_TARGET_LID;
  else if(p->line[0]=='B' && p->line[1]=='1') event->target=VISION_TARGET_BOX;
  else if(p->line[0]!='X' || p->line[1]!='Y') return false;
  if(!integer(p->line,end,&offset,&x) || offset>=end || p->line[offset++]!=',' ||
     !integer(p->line,end,&offset,&y) || offset!=end) return false;
  if(x==-1 && y==-1) event->type=VISION_LOST;
  else if(x>=0 && x<VISION_FRAME_WIDTH && y>=0 && y<VISION_FRAME_HEIGHT) event->type=VISION_XY;
  else return false;
  event->x=x;event->y=y;event->tick=p->line_tick;event->camera_report=true;
  return true;
}

bool VisionProtocol_Feed(VisionProtocol *p,uint8_t byte,uint32_t tick,VisionEvent *event)
{
  bool complete=false;
  (void)memset(event,0,sizeof(*event));
  if(p->have_byte && (p->used!=0U || p->discard) && tick-p->last_byte_tick>VISION_LINE_GAP_MS)
    VisionProtocol_DiscardPartial(p);
  p->last_byte_tick=tick;p->have_byte=true;
  if(byte=='\n') {
    if(!p->discard && p->used>0U) {
      complete=decode(p,event);
      if(complete) ++p->frames;else ++p->bad_frames;
    }
    p->used=0U;p->discard=false;return complete;
  }
  if(p->discard) return false;
  if(p->used>=VISION_LINE_CAPACITY || byte==0U || byte>127U) {
    ++p->bad_frames;VisionProtocol_DiscardPartial(p);return false;
  }
  if(p->used==0U) p->line_tick=tick;
  p->line[p->used++]=byte;
  return false;
}
