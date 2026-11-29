/* Independent cross-check: compile against copied, unmodified MCU RC1 C sources.
 * No network, hardware, or production entry point. */
#include "control_engine.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static uint8_t time_source(void *ctx,uint64_t boot,uint32_t reference,uint32_t now) {
  (void)ctx; (void)now;
  return (uint8_t)(boot==UINT64_C(0x0102030405060708) && reference==123500u);
}
static int hex_digit(char c) {
  if(c>='0' && c<='9') return c-'0';
  if(c>='a' && c<='f') return c-'a'+10;
  if(c>='A' && c<='F') return c-'A'+10;
  return -1;
}
static int parse(const char *text,P6Frame_t *f) {
  uint8_t bytes[74]; size_t n=strlen(text),i;
  if ((n&1u) || n/2>sizeof(bytes)) return 0;
  for(i=0;i<n/2;++i) {
    int high=hex_digit(text[i*2]),low=hex_digit(text[i*2+1]);
    if(high<0 || low<0) return 0;
    bytes[i]=(uint8_t)(high*16+low);
  }
  return P6Wire_Decode(bytes,(uint16_t)(n/2),P6_HOST_TO_MCU,f);
}
static int run(const P6Frame_t *open,const P6Frame_t *goal,const P6Frame_t *lease,
               const P6Frame_t *stop,int goal_first,int lease_first) {
  ControlEngine_t e; EventSlot_t slots[10]; RequestRecord_t records[32];
  ControlEngineConfig_t cfg={{1000u,50u,300u},500u,1500u,60000u};
  SessionOpenFacts_t facts={1u,1u,1u,1u,0u}; uint8_t notify=0u,result;
  if(!ControlEngine_Init(&e,UINT64_C(0x0102030405060708),&cfg,slots,8u,2u,records,32u) ||
     !ControlEngine_BindTimeSource(&e,time_source,0)) return 0;
  result=ControlEngine_Process(&e,open,&facts,123500u,1u,&notify);
  if(result!=0u || notify!=1u) return 0;
  if(goal_first) {
    result=ControlEngine_Process(&e,goal,&facts,123501u,1u,&notify);
    if(result!=0u || notify!=1u || !e.authority.motion_active) return 0;
  }
  result=ControlEngine_Process(&e,stop,&facts,123502u,1u,&notify);
  if(result!=0u || notify!=1u || e.authority.motion_active) return 0;
  if(!goal_first && !lease_first) {
    result=ControlEngine_Process(&e,goal,&facts,123503u,1u,&notify);
    if(result!=5u || notify!=1u || e.authority.motion_active) return 0;
  }
  result=ControlEngine_Process(&e,lease,&facts,123504u,1u,&notify);
  if(result!=5u || notify!=0u || e.authority.motion_active) return 0;
  if(!goal_first && lease_first) {
    result=ControlEngine_Process(&e,goal,&facts,123505u,1u,&notify);
    if(result!=5u || notify!=1u || e.authority.motion_active) return 0;
  }
  if(goal_first) {
    result=ControlEngine_Process(&e,goal,&facts,123505u,1u,&notify);
    if(result!=0u || notify!=1u || e.authority.motion_active ||
       e.action.phase!=ACTION_PHASE_TERMINAL_PENDING) return 0;
  }
  return 1;
}
/* Same RC1 engine: compare terminal-before-revision and revision-before-terminal.
 * stopped=1 is synthetic input, not a physical stop observation. */
static int run_revision(const P6Frame_t *open,const P6Frame_t *goal,int revision_first) {
  ControlEngine_t e; EventSlot_t slots[10]; RequestRecord_t records[32];
  ControlEngineConfig_t cfg={{1000u,50u,300u},500u,1500u,60000u};
  SessionOpenFacts_t facts={1u,1u,1u,1u,0u}; uint8_t notify=0u,result;
  P6Frame_t revision=*goal; P6Control_t c;
  if(!P6Wire_Control(goal,&c)) return 0;
  P6Wire_Put32(revision.payload+12,c.request_id+1u);
  P6Wire_Put32(revision.payload+20,c.revision+1u);
  P6Wire_Put32(revision.payload+24,(uint32_t)(c.target+100));
  if(!ControlEngine_Init(&e,UINT64_C(0x0102030405060708),&cfg,slots,8u,2u,records,32u) ||
     !ControlEngine_BindTimeSource(&e,time_source,0)) return 0;
  if(ControlEngine_Process(&e,open,&facts,123500u,1u,&notify)!=0u ||
     ControlEngine_Process(&e,goal,&facts,123501u,1u,&notify)!=0u) return 0;
  if(revision_first) {
    if(ControlEngine_Process(&e,&revision,&facts,123502u,1u,&notify)!=0u) return 0;
    if(ControlEngine_Complete(&e,c.action_id,c.revision,123503u,1u)) return 0;
    if(!ControlEngine_Complete(&e,c.action_id,c.revision+1u,123504u,1u)) return 0;
    for(unsigned i=0;i<10;i++) if(slots[i].phase==EVENT_SLOT_PUBLISHED)
      return slots[i].value.request_id==c.request_id+1u && slots[i].value.revision==c.revision+1u;
    return 0;
  }
  if(!ControlEngine_Complete(&e,c.action_id,c.revision,123502u,1u)) return 0;
  result=ControlEngine_Process(&e,&revision,&facts,123503u,1u,&notify);
  if(result!=5u || e.authority.motion_active || e.action.phase!=ACTION_PHASE_TERMINAL_PENDING) return 0;
  if(!ControlEngine_Ack(&e,e.authority.boot_id,c.session_id,e.action_event_id)) return 0;
  result=ControlEngine_Process(&e,&revision,&facts,123504u,1u,&notify);
  return result==5u && !e.authority.motion_active;
}
/* STOPPED may be ACKed while the older CANCELLED still occupies its action
 * slot. A new action is accepted only after that old event is ACKed. */
static int run_stopped_before_cancel_ack(const P6Frame_t *open,const P6Frame_t *goal,const P6Frame_t *stop) {
  ControlEngine_t e; EventSlot_t slots[10]; RequestRecord_t records[32];
  ControlEngineConfig_t cfg={{1000u,50u,300u},500u,1500u,60000u};
  SessionOpenFacts_t facts={1u,1u,1u,1u,0u}; uint8_t notify=0u;
  uint32_t cancel_id=0u,stopped_id=0u; P6Control_t g,st; P6Frame_t next=*goal;
  if(!P6Wire_Control(goal,&g) || !P6Wire_Control(stop,&st)) return 0;
  if(!ControlEngine_Init(&e,UINT64_C(0x0102030405060708),&cfg,slots,8u,2u,records,32u) ||
     !ControlEngine_BindTimeSource(&e,time_source,0)) return 0;
  if(ControlEngine_Process(&e,open,&facts,123500u,1u,&notify)!=0u ||
     ControlEngine_Process(&e,goal,&facts,123501u,1u,&notify)!=0u ||
     ControlEngine_Process(&e,stop,&facts,123502u,1u,&notify)!=0u) return 0;
  if(!StopTransaction_Update(&e.stop,&e.events,123602u,1u)) return 0;
  for(unsigned i=0;i<10;i++) if(slots[i].phase==EVENT_SLOT_PUBLISHED) {
    if(slots[i].value.event==4u && slots[i].value.request_id==g.request_id) cancel_id=slots[i].value.event_id;
    if(slots[i].value.event==5u && slots[i].value.request_id==st.request_id) stopped_id=slots[i].value.event_id;
  }
  if(!cancel_id || !stopped_id || !ControlEngine_Ack(&e,e.authority.boot_id,g.session_id,stopped_id) ||
     e.action.phase!=ACTION_PHASE_TERMINAL_PENDING) return 0;
  if(!ControlEngine_Ack(&e,e.authority.boot_id,g.session_id,cancel_id) || e.action.phase!=ACTION_PHASE_IDLE) return 0;
  P6Wire_Put32(next.payload+12,st.request_id+1u);
  P6Wire_Put32(next.payload+16,g.action_id+1u);
  return ControlEngine_Process(&e,&next,&facts,123603u,1u,&notify)==0u && e.authority.motion_active;
}
int main(int argc,char **argv) {
  P6Frame_t open,goal,lease,stop;
  if(argc!=5 || !parse(argv[1],&open) || !parse(argv[2],&goal) ||
     !parse(argv[3],&lease) || !parse(argv[4],&stop)) return 2;
  if(!run(&open,&goal,&lease,&stop,0,0) ||
     !run(&open,&goal,&lease,&stop,0,1) ||
     !run(&open,&goal,&lease,&stop,1,0)) {
    fputs("RC1 C control engine reorder FAIL\n",stderr); return 1;
  }
  if(!run_revision(&open,&goal,0) || !run_revision(&open,&goal,1)) {
    fputs("RC1 C revision/terminal ordering FAIL\n",stderr); return 1;
  }
  if(!run_stopped_before_cancel_ack(&open,&goal,&stop)) {
    fputs("RC1 C STOPPED/CANCELLED ordering FAIL\n",stderr); return 1;
  }
  puts("RC1 C STOPPED ACK first, old CANCELLED ACK then new action accepted PASS");
  puts("RC1 C revision/terminal ordering: old terminal first -> STALE; revision first -> new terminal PASS");
  puts("RC1 C control_engine: STOP barrier, late LEASE, cached GOAL replay PASS");
  return 0;
}

