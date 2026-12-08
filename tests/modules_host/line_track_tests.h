#include "line_track.h"
#include "quintic.h"

/* 真实状态机和协议解析器，HAL/传感器为主机模拟；不代表实车参数验证。 */
static void track_frame(uint8_t mask, float yaw, int counts) {
    grayscale_raw.valid = true;
    grayscale_raw.update_time_ms = tick + 10;
    ++grayscale_raw.frame_count;
    for (int i=0;i<8;++i) grayscale_raw.raw[i] = mask & (1U<<i) ? 400 : 2400;
    Grayscale_Update(grayscale_raw.raw,grayscale_raw.frame_count);
    sample(yaw,counts,-counts,true);
}
static void track_setup(void) {
    tick=0;ingress_size=0;
    memset((void *)&bluetooth_uart_debug,0,sizeof bluetooth_uart_debug);
    Module_Test_Init();Remote_Control_Init();
    input("@489 TURN_TIME 10\n"); assert(fabsf(chassis_control.turn_90_duration_s-.01f)<.00001f);
    input("@490 TURN_TIME 500\n"); assert(fabsf(chassis_control.turn_90_duration_s-.5f)<.0001f);
    input("@491 TURN_TIME 9\n"); assert(fabsf(chassis_control.turn_90_duration_s-.5f)<.0001f);
    uint16_t black[8],white[8];
    for(int i=0;i<8;++i){black[i]=400;white[i]=2400;}
    assert(Grayscale_Set_Calibration(black,white));
    track_frame(24,0,0);input("@501 ZERO CURRENT\n");
    assert(chassis_control.yaw_zero_ready);
}
static void track_config(void) {
    int32_t v[TRACK_VALUE_COUNT];Line_Track_Get_Values(v);
    v[1]=1;v[4]=200;v[5]=30;v[6]=50;v[7]=100;v[8]=400;v[9]=8000;v[23]=40;v[24]=50;
    char command[256];int n=snprintf(command,sizeof command,"@502 TRACK CONFIG3 ");
    for(unsigned i=0;i<TRACK_VALUE_COUNT;++i)n+=snprintf(command+n,sizeof command-n,"%s%ld",i?",":"",(long)v[i]);
    snprintf(command+n,sizeof command-n,"\n");input(command);
    assert(strstr(output,"TRACK_APPLIED"));
}
static void track_turn(void) {
    track_frame(24,0,0);input("@505 RUN TRACK\n");assert(line_track.active);
    for(int i=0;i<30;++i)track_frame(24,0,10);
    assert(chassis_control.ramp_speed==100);
    for(int i=0;i<4;++i)track_frame(15,0,10);
    assert(line_track.state==TRACK_APPROACH && line_track.corner_count==1);
    for(int i=0;i<20;++i)track_frame(15,0,10);
    assert(line_track.state==TRACK_TURN && line_track.heading_deg==90);
}
static void test_quintic(void) {
    /* 最短10ms规划必须被接受，并且不因导数界限被拉长。 */
    for (int sign=-1; sign<=1; sign+=2) {
        Quintic_t fast; Quintic_Reset(&fast);
        assert(Quintic_Plan(&fast, sign*90.0f, .01f, 36180.0f, 450.0f/.01f, 1800.0f/(.01f*.01f)));
        assert(fabsf(fast.duration_s-.01f)<.000001f);
        Quintic_Advance(&fast,.01f);
        assert(!fast.active && fast.state.position==sign*90.0f);
    }

    /* 正负90度均必须在0.1秒内完成参考变化，不能被保守界限拉长。 */
    for (int sign=-1; sign<=1; sign+=2) {
        Quintic_t turn; Quintic_Reset(&turn);
        assert(Quintic_Plan(&turn, sign*90.0f, CHASSIS_TURN_90_DURATION_S,
                           36180.0f, CHASSIS_TURN_RATE_LIMIT, CHASSIS_TURN_ACCEL_LIMIT));
        assert(fabsf(turn.duration_s-.1f)<.00001f);
        for (int i=0;i<10;++i) {
            Quintic_Advance(&turn,.01f);
            assert(sign*turn.state.position>=-.001f && sign*turn.state.position<=90.001f);
            assert(fabsf(turn.state.velocity)<=1687.6f);
            assert(fabsf(turn.state.acceleration)<=51962.0f);
        }
        Quintic_Advance(&turn,.00001f);
        assert(!turn.active && turn.state.position==sign*90.0f);
        assert(turn.state.velocity==0 && turn.state.acceleration==0);
    }

    Quintic_t q;Quintic_Reset(&q);
    assert(Quintic_Plan(&q,3,.35f,3,30,120));
    for(int i=0;i<100;++i){
        Quintic_Advance(&q,.001f);
        assert(fabsf(q.state.position)<=3.001f && fabsf(q.state.velocity)<=30.01f && fabsf(q.state.acceleration)<=120.1f);
    }
    Quintic_State_t before=q.state;
    bool replanned=Quintic_Plan(&q,1,.35f,3,30,120);
    assert(q.state.position==before.position && q.state.velocity==before.velocity && q.state.acceleration==before.acceleration);
    (void)replanned;
    for(int i=0;i<20000;++i){
        if(i%20==0){
            Quintic_State_t saved=q.state;Quintic_t old=q;
            bool ok=Quintic_Plan(&q,3*sinf(i*.013f),.35f,3,30,120);
            assert(q.state.position==saved.position && q.state.velocity==saved.velocity && q.state.acceleration==saved.acceleration);
            if(!ok)assert(memcmp(&old,&q,sizeof q)==0);
        }
        Quintic_Advance(&q,.001f);
        assert(isfinite(q.state.position) && fabsf(q.state.position)<=3.001f);
        assert(fabsf(q.state.velocity)<=30.01f && fabsf(q.state.acceleration)<=120.1f);
    }
    for(int i=0;i<6000;++i)Quintic_Advance(&q,.001f);
    assert(!q.active && q.state.velocity==0 && q.state.acceleration==0);
    assert(Quintic_Plan(&q,0,.35f,3,30,120));
    for(int i=0;i<6000;++i)Quintic_Advance(&q,.001f);
    assert(q.state.position==0);
    assert(!Quintic_Plan(&q,NAN,.35f,3,30,120));
    puts("PASS: quintic continuous replanning, rejected-plan retention, 20000 bounded samples and final derivatives.");
}
static void test_line_track(void) {
    test_quintic();
    /* 连续直行应按线位置修正航向，灵敏度、死区和限幅分别有效。 */
    track_setup();track_config();
    int32_t tuned[TRACK_VALUE_COUNT];Line_Track_Get_Values(tuned);tuned[30]=2000;
    assert(Line_Track_Configure(tuned));input("@600 RUN TRACK\n");
    for(int i=0;i<80;++i)track_frame(6,0,10);
    assert(line_track.state==TRACK_STRAIGHT && line_track.line_position==-2000);
    assert(fabsf(line_track.correction_target_deg-3.0f)<.001f); // 2*(2000-350)/1000=3.3，限为3
    assert(chassis_control.settings.target_yaw_deg>2.9f);
    input("@601 MODE APP\n");assert(strstr(output,"STOP_FIRST"));
    assert(remote_control.operating_mode==REMOTE_OPERATING_DEBUG);
    for(int i=0;i<200;++i)track_frame(96,0,10);
    assert(line_track.correction_target_deg==-3.0f && chassis_control.settings.target_yaw_deg < -2.9f);
    for(int i=0;i<100;++i)track_frame(24,0,10);
    assert(line_track.correction_target_deg==0 && fabsf(line_track.correction_deg)<.01f);
    input("@602 STOP\n");input("@603 MODE APP\n");
    assert(remote_control.operating_mode==REMOTE_OPERATING_APPLICATION && strstr(output,"MODE_APP"));
    input("@604 CAL BLACK\n");assert(strstr(output,"APP_MODE_LOCKED"));
    input("@604 CONFIG base=100;yaw=0;akp=2000;aki=0;akd=0;skp=200;ski=600;skd=0\n");
    assert(strstr(output,"APP_MODE_LOCKED"));
    char locked_config[320];int locked_len=snprintf(locked_config,sizeof locked_config,"@604 TRACK CONFIG3 ");
    for(unsigned i=0;i<TRACK_VALUE_COUNT;++i)
        locked_len+=snprintf(locked_config+locked_len,sizeof locked_config-locked_len,"%s%ld",i?",":"",(long)tuned[i]);
    snprintf(locked_config+locked_len,sizeof locked_config-locked_len,"\n");input(locked_config);
    assert(strstr(output,"APP_MODE_LOCKED"));
    input("@605 TURN 90000\n");assert(strstr(output,"APP_MODE_LOCKED"));
    input("@606 BASE 20\n");assert(strstr(output,"BASE_MUST_BE_TURN_SPEED_TO_500"));
    input("@607 BASE 120\n");assert(strstr(output,"BASE_APPLIED"));
    assert(line_track.settings.cruise_speed==120 && chassis_control.settings.base_speed==120);
    input("@608 RUN TRACK\n");assert(line_track.active && chassis_control.motion_speed==120);
    input("@609 STOP\n");input("@610 MODE DEBUG\n");
    assert(remote_control.operating_mode==REMOTE_OPERATING_DEBUG);
    tuned[30]=0;assert(Line_Track_Configure(tuned));input("@611 RUN TRACK\n");
    for(int i=0;i<60;++i)track_frame(6,0,10);
    assert(line_track.correction_target_deg==0 && line_track.correction_deg==0);
    input("@612 STOP\n");
    puts("PASS: straight weighted steering, gain/deadband/saturation, mode stop interlock, APP locks and base speed.");
    track_setup();input("@500 RUN TRACK\n");assert(!line_track.active);
    input("@500 TRACK CONFIG 0,1,100,40,0,80,150,300,400,8000,5000,3000,90000,255,24,239,15,247,240,231,6,231,96,0\n");
    assert(strstr(output,"INVALID_COMMAND")); // 旧软件不能静默改变新算法
    track_config();
    int32_t saved[TRACK_VALUE_COUNT];Line_Track_Get_Values(saved);
    int32_t bad[TRACK_VALUE_COUNT];memcpy(bad,saved,sizeof bad);bad[17]=bad[15];bad[18]=bad[16];
    assert(!Line_Track_Configure(bad));assert(line_track.settings.rules[2].black==240);
    bad[28]=720001;assert(!Line_Track_Configure(bad));
    input("@503 TRACK CONFIG2 0,1,90\n");assert(strstr(output,"INVALID_COMMAND"));
    grayscale.calibrated=false;input("@504 RUN TRACK\n");assert(!line_track.active);grayscale.calibrated=true;
    track_turn();
    input("@506 TURN 90000\n");assert(strstr(output,"STOP_TRACK_FIRST"));
    for(int i=0;i<10;++i)track_frame(i%3==0?0:i%3==1?255:240,45,10);
    assert(line_track.state==TRACK_TURN && line_track.corner_count==1 && chassis_control.settings.target_yaw_deg==90);
    assert(chassis_control.heading_trajectory_active);
    assert(chassis_control.reference_yaw_deg > 0 && chassis_control.reference_yaw_deg < 90);
    /* 即使实际角度提前到达，也必须等待参考轨迹结束，不能提前找线。 */
    for(int i=0;i<20;++i)track_frame(24,90,10);
    assert(line_track.state==TRACK_TURN);
    for(int i=0;i<240;++i)track_frame(24,45,10);
    assert(!chassis_control.heading_trajectory_active);
    assert(fabsf(chassis_control.reference_yaw_deg-90)<.001f);
    for(int i=0;i<3;++i)track_frame(24,89.5f,10);
    assert(line_track.state==TRACK_TURN);
    track_frame(24,88,10);assert(line_track.turn_aligned_ms==0);
    for(int i=0;i<8;++i)track_frame(24,90,10);
    assert(line_track.state==TRACK_RECOVER);
    for(int i=0;i<30;++i)track_frame(6,90,10);
    assert(line_track.line_position<-1900 && line_track.correction_target_deg>0 && line_track.correction_deg>0);
    for(int i=0;i<100;++i)track_frame(96,90,10);
    assert(line_track.correction_target_deg<0 && line_track.correction_deg<0);
    for(int i=0;i<150;++i)track_frame(24,90,10);
    assert(line_track.state==TRACK_STRAIGHT && line_track.armed);
    for(int i=0;i<4;++i)track_frame(240,90,10);
    for(int i=0;i<20;++i)track_frame(240,90,10);
    assert(line_track.state==TRACK_TURN && line_track.heading_deg==0 && line_track.corner_count==2);
    input("@508 STOP\n");assert(!line_track.active && !wheel_feedback.running);

    track_setup();track_config();saved[0]=1;saved[1]=1;assert(Line_Track_Configure(saved));
    track_frame(24,0,0);input("@509 RUN TRACK\n");
    for(int i=0;i<4;++i)track_frame(240,0,10);
    assert(line_track.state==TRACK_APPROACH && line_track.turn_direction==1);
    input("@510 STOP\n");
    track_frame(6,0,0);assert(line_track.line_position>1900); // 位置权重与二值规则共同反转

    track_setup();track_config();track_turn();
    for(int i=0;i<310;++i)track_frame(24,45,10);
    track_frame(24,90,10);
    for(int i=0;i<8;++i)sample(90,10,-10,true); // 灰度仍新鲜，但不出新帧；到位不依赖灰度帧
    assert(line_track.state==TRACK_RECOVER);
    for(int i=0;i<2;++i)sample(90,10,-10,true);
    assert(line_track.correction_deg==0); // 等待转弯完成后的第一帧
    for(int i=0;i<42;++i)track_frame(255,90,0);
    assert(!line_track.active && line_track.error==TRACK_ERROR_LOST); // 全黑不是“已居中”

    track_setup();track_config();track_turn();track_frame(24,90,10);
    for(int i=0;i<10;++i){
        grayscale_raw.update_time_ms=tick+10;++grayscale_raw.frame_count;
        Grayscale_Update(grayscale_raw.raw,grayscale_raw.frame_count);sample(90,10,-10,false);
    }
    assert(line_track.state==TRACK_TURN); // 同一份IMU缓存不能完成连续到位
    input("@510 STOP\n");

    track_setup();track_config();input("@511 RUN TRACK\n");
    for(int i=0;i<42;++i)track_frame(0,0,0);
    assert(!line_track.active && line_track.error==TRACK_ERROR_LOST);
    track_setup();track_config();input("@512 RUN TRACK\n");
    for(int i=0;i<12;++i)sample(0,0,0,true);
    assert(!line_track.active && line_track.error==TRACK_ERROR_GRAY);
    track_setup();track_config();input("@513 RUN TRACK\n");
    for(int i=0;i<810;++i)track_frame(15,0,0);
    assert(!line_track.active && line_track.error==TRACK_ERROR_TIMEOUT);
    track_setup();track_config();input("@514 RUN TRACK\n");tick+=1501;Remote_Control_Task();
    assert(!line_track.active && chassis_control.fault==CHASSIS_FAULT_LINK);

    track_setup();track_config();track_frame(129,0,0);assert(!line_track.line_position_valid);
    track_frame(24,0,0);assert(line_track.line_position_valid && line_track.line_position==0);
    tick+=260;
    for(int i=0;i<10 && !strstr(output,"\"kind\":\"track\"");++i)Remote_Control_Task();
    assert(strstr(output,"\"kind\":\"track\""));
    FILE *f=fopen("build/host-tests/track_telemetry.json","w");assert(f);fputs(output,f);fclose(f);
    puts("PASS: track v2 protocol, mapping, turn isolation, continuous IMU settle, weighted recovery, rearm, stale/ambiguous/lost/timeout/link stop.");
}
