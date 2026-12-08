/* 使用真实DMA FIFO、Emm解析、云台PID、蓝牙协议；模拟驱动响应和理想速度执行。 */
static float simulated_angle[2], simulated_rpm[2];
static uint16_t simulated_dma_position[2];
static bool simulated_drop[2], simulated_reject_enable, simulated_home_enabled[2];
static void gimbal_driver_reply(uint8_t axis) {
    const EMM_Motor_Feedback_t *feedback = axis ? &emm_pitch_feedback : &emm_motor_feedback;
    uint8_t function = feedback->pending_function;
    if (!function || simulated_drop[axis]) return;
    uint8_t *command = axis ? pitch_last_tx : yaw_last_tx;
    assert(command[0] == 1); // 两条独立串口都使用地址1
    uint8_t frame[32] = {1, function, 2, 0x6B};
    unsigned length = 4;
    if (function == 0x36) {
        uint32_t value = (uint32_t)lroundf(fabsf(simulated_angle[axis])*65536.0f/360.0f);
        frame[2] = simulated_angle[axis] < 0;
        frame[3] = (uint8_t)(value >> 24); frame[4] = (uint8_t)(value >> 16);
        frame[5] = (uint8_t)(value >> 8); frame[6] = (uint8_t)value; frame[7] = 0x6B;
        length = 8;
    } else if (function == 0x35) {
        uint16_t value = (uint16_t)fabsf(simulated_rpm[axis]);
        frame[2] = simulated_rpm[axis] < 0; frame[3] = value >> 8;
        frame[4] = (uint8_t)value; frame[5] = 0x6B; length = 6;
    } else if (function == 0x22) {
        /* 读取回零参数：模式、方向、转速、超时、碰撞检测参数、上电触发。 */
        frame[2] = 0x00;                         /* 单圈就近回零 */
        frame[3] = 0x00;                         /* CW */
        frame[4] = 0x00; frame[5] = 30;          /* 30 RPM */
        frame[6] = 0x00; frame[7] = 0x00; frame[8] = 0x27; frame[9] = 0x10;
        frame[10] = 0x01; frame[11] = 0x2C;     /* 碰撞检测转速 300 RPM */
        frame[12] = 0x03; frame[13] = 0x20;     /* 碰撞检测电流 800 mA */
        frame[14] = 0x00; frame[15] = 60;       /* 碰撞检测时间 60 ms */
        frame[16] = simulated_home_enabled[axis] ? 1 : 0;
        frame[17] = 0x6B;
        length = 18;
    } else if (function == 0x3B) {
        /* 模拟驱动器已经完成自动回零；回零后累计位置回到原点。 */
        frame[2] = 0x00;
        frame[3] = 0x6B;
        if (simulated_home_enabled[axis]) simulated_angle[axis] = 0;
    } else if (function == 0x4C) {
        assert(command[2] == 0xAE && command[3] == 1 && command[4] == 0);
        assert(command[6] == 0 && command[7] == GIMBAL_HOME_SPEED_RPM);
        assert(command[8] == 0 && command[9] == 0 && command[10] == 0x61 && command[11] == 0xA8);
        assert(command[18] == 1 && command[19] == 0x6B);
        simulated_home_enabled[axis] = true;
    } else if (function == 0x9A) {
        simulated_angle[axis] = 0;
    } else if (function == 0x3A) frame[2] = 1;
    else if (function == 0xF3 && simulated_reject_enable) frame[2] = 0xE2;
    else if (function == 0xF6) simulated_rpm[axis] = ((command[3]<<8)|command[4]) * (command[2] ? -1 : 1);
    else if (function == 0xFE) simulated_rpm[axis] = 0;
    // 每字节推进DMA位置，覆盖环形缓冲回绕和分包解析。
    for (unsigned i=0;i<length;++i) {
        if (simulated_dma_position[axis] == 128) simulated_dma_position[axis] = 0;
        motor_dma[axis][simulated_dma_position[axis]++] = frame[i];
        event_type=HAL_UART_RXEVENT_IDLE;
        (axis ? &huart2 : &huart1)->hdmarx->remaining=128-simulated_dma_position[axis];
        BSP_MotorUART_RxEvent(axis ? &huart2 : &huart1,simulated_dma_position[axis]);
    }
}
static void gimbal_run(unsigned milliseconds, bool heartbeat) {
    for (unsigned i=0;i<milliseconds;++i) {
        ++tick;
        for (unsigned axis=0;axis<2;++axis) simulated_angle[axis] += simulated_rpm[axis]*0.006f;
        Module_Test_Task();
        gimbal_driver_reply(0); gimbal_driver_reply(1);
        if (heartbeat && tick%200==0) input("@900 PING\n");
        Remote_Control_Task();
        if (strstr(output,"\"kind\":\"gimbal\"")) {
            FILE *file=fopen("build/host-tests/gimbal_telemetry.json","w");
            assert(file);fputs(output,file);fclose(file);
        }
    }
}
static void gimbal_boot_fixture(void) {
    tick=0; uart_tx_result=HAL_OK; simulated_reject_enable=false;
    ingress_size=0; output[0]=0;
    memset(simulated_rpm,0,sizeof simulated_rpm);
    memset(simulated_dma_position,0,sizeof simulated_dma_position);
    memset(simulated_drop,0,sizeof simulated_drop);
    for (uint8_t axis=0;axis<2;++axis) {
        EMM_Motor_Select(axis); EMM_Motor_Init(1); BSP_MotorUART_Init_Channel(axis);
    }
    Gimbal_Init(true,true); Remote_Control_Init();
    gimbal_run(2200,true);
}
static void gimbal_reset_fixture(void) {
    memset(simulated_angle,0,sizeof simulated_angle);
    memset(simulated_home_enabled,0,sizeof simulated_home_enabled);
    gimbal_boot_fixture();
    assert(Gimbal_All_Stopped_Confirmed());
    assert(gimbal_control[0].zero_ready && gimbal_control[1].zero_ready);
}
static void test_gimbal(void) {
    gimbal_reset_fixture();
    unsigned before_yaw = yaw_tx_count[0xF6], before_pitch = pitch_tx_count[0xF6];
    assert(!Gimbal_Any_Active() && simulated_rpm[0]==0 && simulated_rpm[1]==0);
    input("@301 GIMBAL 0 CONFIG 200,0,0,5000,500,-180000,180000\n");
    assert(strstr(output,"GIMBAL_CONFIGURED_RAM"));
    input("@302 GIMBAL 1 CONFIG 200,0,0,5000,500,-90000,90000\n");
    assert(strstr(output,"GIMBAL_CONFIGURED_RAM"));
    input("@303 GIMBAL 2 TARGET 10000\n");assert(strstr(output,"INVALID_COMMAND"));
    input("@304 GIMBAL 1 TARGET 91000\n");assert(strstr(output,"CHECK_FEEDBACK"));
    input("@305 GIMBAL 0 TARGET 10000\n");assert(strstr(output,"GIMBAL_ACCEPTED"));
    input("@306 GIMBAL 1 TARGET -10000\n");assert(strstr(output,"GIMBAL_ACCEPTED"));
    gimbal_run(50,true);
    assert(simulated_rpm[0]>0 && simulated_rpm[1]<0);
    input("@307 GIMBAL 0 CONFIG 300,0,0,5000,500,-180000,180000\n");
    assert(strstr(output,"STOP_AXIS_OR_CHECK_PARAMETERS") && gimbal_control[0].settings.kp==0.2f);
    input("@308 GIMBAL 0 ZERO\n");assert(strstr(output,"NEED_CONFIRMED_STOP"));
    gimbal_run(5000,true);
    for (unsigned axis=0;axis<2;++axis) {
        assert(gimbal_control[axis].state==GIMBAL_ANGLE && gimbal_control[axis].reached);
        assert(fabsf(gimbal_control[axis].angle_error_deg)<=0.5f && simulated_rpm[axis]==0);
        assert(gimbal_control[axis].sample_interval_ms<=30);
    }
    assert(yaw_tx_count[0xF6]>before_yaw && pitch_tx_count[0xF6]>before_pitch);
    input("@309 GIMBAL 0 REL -90000\n");
    assert(fabsf(gimbal_control[0].target_angle_deg-(simulated_angle[0]-90))<0.02f);
    input("@310 STOP\n"); gimbal_run(50,true);assert(Gimbal_All_Stopped_Confirmed());
    input("@311 GIMBAL 0 ZERO\n");assert(strstr(output,"GIMBAL_ZEROED"));
    input("@312 GIMBAL 0 JOG 2000,200\n");gimbal_run(100,true);
    assert(gimbal_control[0].state==GIMBAL_JOG && simulated_rpm[0]==2);
    gimbal_run(200,true);assert(gimbal_control[0].stop_confirmed && simulated_rpm[0]==0);
    input("@313 GIMBAL 1 JOG -2000,10000\n");gimbal_run(100,true);
    simulated_drop[1]=true;gimbal_run(700,true);
    assert(!Gimbal_Any_Active() && !gimbal_control[1].stop_confirmed && gimbal_control[1].fault);
    // 电机RX断开时不能保证实体停车；只验证发送停止并报告未确认。
    input("@314 RESET\n");unsigned resets_before=reset_count;gimbal_run(710,true);
    assert(reset_count==resets_before);
    simulated_drop[1]=false; input("@315 STOP\n");gimbal_run(50,true);
    assert(Gimbal_All_Stopped_Confirmed());
    input("@316 RESET\n");
    input("@317 GIMBAL 0 TARGET 10000\n");assert(strstr(output,"RESET_IN_PROGRESS"));
    gimbal_run(120,true);assert(reset_count>resets_before);

    gimbal_reset_fixture();
    simulated_reject_enable=true;
    before_yaw=yaw_tx_count[0xF6];
    input("@318 GIMBAL 0 TARGET 10000\n");gimbal_run(50,true);
    assert(gimbal_control[0].fault==GIMBAL_FAULT_REPLY && yaw_tx_count[0xF6]==before_yaw);
    simulated_reject_enable=false;
    input("@319 GIMBAL 0 JOG 2000,10000\n");gimbal_run(100,true);
    gimbal_run(1600,false);assert(!Gimbal_Any_Active() && remote_control.link_timeout && simulated_rpm[0]==0);
    input("@320 MODE APP\n");input("@321 GIMBAL 0 TARGET 10000\n");assert(strstr(output,"APP_MODE_LOCKED"));

    /* 角度运动中丢失心跳，两轴都必须停止，不能只覆盖JOG。 */
    gimbal_reset_fixture();
    assert(Gimbal_Set_Target_Angle(0, 80));
    assert(Gimbal_Set_Target_Angle(1, -60));
    gimbal_run(100,true);
    assert(gimbal_control[0].state == GIMBAL_ANGLE);
    gimbal_run(1700,false);
    assert(gimbal_control[0].fault == GIMBAL_FAULT_LINK);
    assert(gimbal_control[1].fault == GIMBAL_FAULT_LINK);
    assert(Gimbal_All_Stopped_Confirmed());
    assert(simulated_rpm[0] == 0 && simulated_rpm[1] == 0);
    unsigned queries_before = pitch_tx_count[0x36]+pitch_tx_count[0x35]+pitch_tx_count[0x3A];
    gimbal_run(1000,true);
    unsigned queries_after = pitch_tx_count[0x36]+pitch_tx_count[0x35]+pitch_tx_count[0x3A];
    assert(queries_after-queries_before <= 20);
    assert(!Gimbal_Any_Active());

    /* 通信恢复后，故障诊断不能自己制造位置过期；仍须保持停止等人工启动。 */
    for (unsigned i=0; i<1000; ++i) {
        gimbal_run(1,true);
        assert(gimbal_control[0].position_fresh && gimbal_control[1].position_fresh);
        assert(!Gimbal_Any_Active());
        assert(simulated_rpm[0] == 0 && simulated_rpm[1] == 0);
    }
    assert(Gimbal_Jog(0,1,100));
    gimbal_run(200,true);
    assert(gimbal_control[0].stop_confirmed && simulated_rpm[0] == 0);

    /* 选择yaw时，pitch忙必须拒绝；只有yaw忙不能误拒绝pitch。 */
    gimbal_reset_fixture();
    EMM_Motor_Select(0);
    emm_motor_feedback.pending_function = 0;
    emm_pitch_feedback.pending_function = 0x36;
    assert(!Gimbal_Set_Mechanical_Home(1));
    emm_pitch_feedback.pending_function = 0;
    emm_motor_feedback.pending_function = 0x36;
    assert(Gimbal_Set_Mechanical_Home(1));
    emm_motor_feedback.pending_function = 0;

    /* 手动摆到姿态后记录机械零点，并确认下次启动会回到该点。 */
    gimbal_reset_fixture();
    simulated_angle[0] = 37.0f;
    input("@322 GIMBAL 0 HOME_SET\n");
    assert(strstr(output,"GIMBAL_HOME_SETTING"));
    gimbal_run(100,true);
    assert(gimbal_control[0].mechanical_home_saved && simulated_home_enabled[0]);
    assert(gimbal_control[0].state==GIMBAL_ANGLE && gimbal_control[0].target_angle_deg==0.0f);
    simulated_angle[1] = -12.0f;
    input("@323 GIMBAL 1 HOME_SET\n");
    assert(strstr(output,"GIMBAL_HOME_SETTING"));
    gimbal_run(100,true);
    assert(gimbal_control[1].mechanical_home_saved && simulated_home_enabled[1]);
    assert(gimbal_control[1].state==GIMBAL_ANGLE && gimbal_control[1].target_angle_deg==0.0f);

    /* 驱动器已经保存上电回零参数；模拟上电时当前位置偏离原点。 */
    simulated_angle[0] = -24.0f;
    simulated_angle[1] = 16.0f;
    simulated_home_enabled[0] = true;
    simulated_home_enabled[1] = true;
    simulated_angle[0] = -24.0f;
    simulated_angle[1] = 16.0f;
    gimbal_boot_fixture();
    assert(gimbal_control[0].mechanical_home_saved && gimbal_control[1].mechanical_home_saved);
    assert(gimbal_control[0].zero_ready && gimbal_control[1].zero_ready);
    assert(gimbal_control[0].state==GIMBAL_ANGLE && gimbal_control[1].state==GIMBAL_ANGLE);
    assert(fabsf(gimbal_control[0].actual_angle_deg) <= 0.5f);
    assert(fabsf(gimbal_control[1].actual_angle_deg) <= 0.5f);

    puts("PASS gimbal: signed dual-axis PID convergence, DMA wrap, fresh feedback, quantization, relative target, limits, jog timeout, ACK failure, link stop, reset interlock, mechanical-home save/restore and APP lock.");
}
