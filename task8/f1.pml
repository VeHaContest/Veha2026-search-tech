#ifndef FIX
#define FIX 0                                    /* FIX = 1 - fix is switched on */
#endif

#define NEED(x) (x)                              /* power, needed for speed = x */

/* 1=50kV */
#define VMAX 4                                   /* vehicle max speed */
#define VSC  2                                   /* max speed while safety car is on the road */
#define L    4                                   /* mini-sector length */
#define SMAX 4                                   /*  ES capacity */
#define B    6                                   /* MGU-K budget per one mini-sector in rain */
#define ICEMAX 8                                 /* Max value for engine 400kV */
#define KMAX 7                                   /* Max value for MGU-K 350kV */
#define KWET 5                                   /* Rain Limit for MGU-K  250kV */
#define MIN(a,b) ((a) <= (b) -> (a) : (b))       /* min macro */

/* environment */
byte pedal;                                      /* 0..3: gaz 0, 1/3, 2/3, full */
bool brake;
bool sc;                                         /* is safety car present */
bool wet;                                        /* wet road (always) */

/* bolid state */
byte v;                                          /* 0..4 */
byte pos = 0;                                    /* 0..3, pos in mini-sector */
byte used = 0;                                   /* 0..B, wasted budget in mini-sector */
byte soc;                                        /* 0..SMAX, ES charge */
bool running = true;                             /* is ICE on */
byte boost;                                      /* 0..2, bolid's supercharging */

/* computing electronic exits (computes from current state) */
byte demand /* pilot's request */ , avail /* available from ICE power now */, dlim  /* curr MGU-K limit */, iceW /* part of ICE power for wheels */ , 
deploy /* MGU-K return for wheels */, hIce /* MGU-K charging from ICE */, hBrk /* energy recover while breaking */ , w /* result wheels power */, 
load /* result load for ICE */, vcap /* curr max speed */;

bool lock  /* sector's budget limit is empty */, drive /* gaz + ICE is on + break=false */, stall /* load > avail => fall down in next tact */, 
exFlow /* exhaust flow that spins the EX */ , restart /* ICE can be restarted with MGU-K starter */, cross /* car swaps to new mini-sector in curr tact */;

/* brain */
inline outputs() { 

  /* pilot's req */
  demand = pedal * 4;

  /* ICE + TC */
  avail  = (running -> MIN(ICEMAX, 1 + v + 2 * boost) : 0);

  /* CE: energy of mini-sector */
  dlim   = (wet -> KWET : KMAX);                                          /* 5 : 7 */
  lock   = (wet && used >= B);                                            /* =true only for wet weather */ 
  drive  = (running && !brake && pedal > 0);

  /* CE: power distribution */
  if
  :: drive && lock && !FIX -> iceW = 0;                                   /* ERROR: all in charge */
  :: else -> iceW = (drive -> MIN(demand, avail) : 0)
  fi;

  /* MGU-K adds necessary */	
  deploy = ((drive && !lock && soc > 0) -> MIN(demand - iceW, dlim) : 0); /* iceW <= demand */

  if
  :: drive && lock && !FIX -> hIce = MIN(demand, KMAX)                    /* ERROR: all pedal request is given for charge -> MGU-K */
  :: drive && lock && FIX && soc < SMAX -> hIce = MIN(avail - iceW, KMAX) /* only overage && give only what stays after wheels */
  :: else -> hIce = 0
  fi;

  /* higher speed -> higher energy recovery */
  hBrk   = ((brake && soc < SMAX) -> MIN(v, KMAX) : 0); 
  w      = iceW + deploy;                                                 /* power on wheels */
  load   = iceW + hIce;                                                   /* load for crankshaft of ICE */
  stall  = (running && load > avail);                                     /* ICE is died -> stalls */
  exFlow = (running && load >= 2);                                        /* exhaust flow spins the EX */

  restart = (!running && pedal > 0 && soc > 0 && (FIX || !lock));         /* in healthy car restart is always available */
  vcap   = (sc -> VSC : VMAX);                                            /* safety car is not faster than 2 */
  cross  = (pos + v >= L)                                                 /* cross mini-sector board in current tact */
}

inline trace_tick() {
  printf("TICK v=%d pos=%d used=%d lock=%d | pedal=%d brake=%d sc=%d wet=%d | ICE=%d boost=%d avail=%d | iceW=%d deploy=%d hIce=%d load=%d w=%d soc=%d stall=%d\n",
         v, pos, used, lock, pedal, brake, sc, wet, running, boost, avail, iceW, deploy, hIce, load, w, soc, stall)
}

/* physics */
inline plant() {
  /* vehicle dynamics */
  if
  :: brake || (sc && v > VSC) -> v = (v > 0 -> v - 1 : 0)
  :: else ->
     if
     :: w > NEED(v) && v < vcap -> v++   /* simple relation: p(v) = v*/
     :: w < NEED(v) -> v--
     :: else -> skip
     fi
  fi;

  /* mini-sector && budget (pos calculated with speed before changes) */
  if
  :: cross -> used = 0
  :: else  -> used = MIN(used + deploy, B)
  fi;
  pos = (pos + oldv) % L;

  /* ES */
  if
  :: deploy > 0 || restart -> soc--
  :: else -> if :: (hIce > 0 || hBrk > 0) && soc < SMAX -> soc++ :: else -> skip fi
  fi;

  /* ICE */
  if :: stall -> running = false :: restart -> running = true :: else -> skip fi;

  /* TC */
  if
  :: exFlow && boost < 2 -> boost++
  :: !exFlow && boost > 0 -> boost--
  :: else -> skip
  fi
}

byte np /* next tact pedal */, oldv /* speed before update */; bool nb /* next tact break */, nsc /* next tact safety car */;

active proctype Car() {
  /* non-determine init state */
  atomic {
    if :: wet = true :: wet = false fi;
    if :: v = 0 :: v = 1 :: v = 2 :: v = 3 :: v = 4 fi;
    if :: soc = 0 :: soc = 1 :: soc = 2 :: soc = 3 :: soc = 4 fi;
    if :: boost = 0 :: boost = 1 :: boost = 2 fi;
    if :: sc = true :: sc = false fi;
    if :: pedal = 0; brake = true :: pedal = 0; brake = false
       :: pedal = 1; brake = false :: pedal = 2; brake = false
       :: pedal = 3; brake = false fi;
    
    d_step { outputs() };
    trace_tick()
  };


  do
  :: atomic {
       /* Driver && Track choose next tact exits */
       if :: nsc = true :: nsc = false fi;
       if :: np = 0; nb = true :: np = 0; nb = false :: np = 1; nb = false
          :: np = 2; nb = false :: np = 3; nb = false fi;
       d_step {
         oldv = v;
         plant();
         pedal = np; brake = nb; sc = nsc;
         np = 0; nb = false; nsc = false; oldv = 0;   /* clean helpers */
         outputs()
       };
       trace_tick()
     }
  od
}