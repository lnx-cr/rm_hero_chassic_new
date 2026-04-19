#ifndef __REMOTE_TASK_H
#define __REMOTE_TASK_H
#include "struct_typedef.h"





void Remote_init(void);

#define KEY_W               RC_Ctl.kb.bit.W		
#define KEY_S               RC_Ctl.kb.bit.S		
#define KEY_A               RC_Ctl.kb.bit.A		
#define KEY_D               RC_Ctl.kb.bit.D	
#define KEY_SHIFT           RC_Ctl.kb.bit.SHIFT	
#define KEY_CTRL            RC_Ctl.kb.bit.CTRL		
#define KEY_Q               RC_Ctl.kb.bit.Q		
#define KEY_E               RC_Ctl.kb.bit.E		
#define KEY_R               RC_Ctl.kb.bit.R		
#define KEY_F               RC_Ctl.kb.bit.F		
#define KEY_G               RC_Ctl.kb.bit.G
#define KEY_Z               RC_Ctl.kb.bit.Z
#define KEY_X               RC_Ctl.kb.bit.X
#define KEY_C               RC_Ctl.kb.bit.C
#define KEY_V               RC_Ctl.kb.bit.V
#define KEY_B               RC_Ctl.kb.bit.B
#define SHIFT_Flag          RC_Ctl.flag.shift
#define CTRL_Flag           RC_Ctl.flag.ctrl
#define Q_Flag              RC_Ctl.flag.q
#define E_Flag              RC_Ctl.flag.e
#define F_Flag              RC_Ctl.flag.f
#define G_Flag              RC_Ctl.flag.g
#define R_Flag              RC_Ctl.flag.r
#define Z_Flag              RC_Ctl.flag.z
#define X_Flag              RC_Ctl.flag.x
#define C_Flag              RC_Ctl.flag.c
#define V_Flag              RC_Ctl.flag.v
#define B_Flag              RC_Ctl.flag.b

#define KEY_ALL_CODE        RC_Ctl.kb.key_code

/*Êó±êÈýÖáµÄÒÆ¶¯ËÙ¶È*/
#define    MOUSE_X_MOVE_SPEED    (RC_Ctl.mouse.x)
#define    MOUSE_Y_MOVE_SPEED    (RC_Ctl.mouse.y)
#define    MOUSE_Z_MOVE_SPEED    (RC_Ctl.mouse.z)

/* ¼ì²âÊó±ê°´¼ü×´Ì¬ */
#define    MOUSE_LEFT    (RC_Ctl.mouse.press_l )
#define    MOUSE_RIGH    (RC_Ctl.mouse.press_r )

/* ¼ì²â¼üÅÌ°´¼ü×´Ì¬ */
#define KEY_UP                    0x00
#define KEY_DOWN                  0x01
		 

#endif
