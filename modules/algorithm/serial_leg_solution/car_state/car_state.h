#ifndef _CAR_STATE_H_
#define _CAR_STATE_H_
#include"solution_def.h"

void ErrorDetect(ObsState *obs_state,Chassis_Ctrl_Cmd_t *cmd);
void ObsStateInit(ObsState *obs_state);

void GetUpUpdate(ObsState *obs_state);
#endif
