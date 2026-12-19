/* ============================ LTL-properties ============================ */

/* functional props */
ltl R1_traction     { [] (drive -> w > 0) }                                /* safety: pedal is pressed -> power on wheels */
ltl R2_no_stall     { [] running }                                         /* safety: ICE is always on */
ltl R6_recover      { [] ( ([] (pedal > 0 && !brake)) -> <> (v >= 2) ) }   /* liveness: if pedal is pressed && no break
                                                                              bolid will reach at least a temp of safety-car */

/* regulatory && liveness props */                                                                           
ltl R3_wet_limit    { [] (wet -> deploy <= KWET) }                         /* MGU-K gives <= 250kV in wet weather */
ltl R4_no_overdrive { [] (w <= demand && (brake -> w == 0)) }              /* power on wheels leq than pilot reqs && if break
                                                                              is pressed -> no power on wheels */
ltl R5_battery      { [] (deploy > 0 -> soc > 0) }                         /* MGU-K works only of ES is not empty */
ltl R7_dry_ok       { [] ( ([] (!wet && pedal > 0 && !brake))              
                                           -> <> (v >= 2) ) }              /* if weather is good bolid will reach at 
                                                                              least a temp of safety-car */

/* R8 whose speed <= safety-car is never locked */
ltl R8_fast_no_lock  { [] ( (v >= 2 && used == 0 && [] (v >= 2)) -> [] !lock ) }
