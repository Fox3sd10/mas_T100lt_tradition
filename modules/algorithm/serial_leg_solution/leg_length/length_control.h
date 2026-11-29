#ifndef LENGTH_CONTROL_H
#define LENGTH_CONTROL_H

#include "solution_def.h"

void length_init(void);
void length_control(ObsState *obs_state,Chassis_Ctrl_Cmd_t *chassis_cmd);
const Length *Length_get(void);

#endif // 