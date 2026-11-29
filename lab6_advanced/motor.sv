// This module take "mode" input and control two motors accordingly.
// clk should be 100MHz for PWM_gen module to work correctly.
// You can modify / add more inputs and outputs by yourself.
module motor(
    input logic clk,
    input logic rst,
    input logic [2:0] mode,
    output logic [1:0] pwm,
    output logic [1:0] r_IN,
    output logic [1:0] l_IN
);
    logic [9:0] left_motor, right_motor;
    logic left_pwm, right_pwm;
    assign pwm = {left_pwm, right_pwm};

    PWM_gen m0 (
        .clk(clk),
        .rst(rst),
        .freq(32'd25000),
        .duty(left_motor),
        .PWM(left_pwm)
    );
    
    PWM_gen m1 (
        .clk(clk),
        .rst(rst),
        .freq(32'd25000),
        .duty(right_motor),
        .PWM(right_pwm)
    );

    // TODO: trace the rest of motor.v and control the speed and direction of the two motors
    // ========================Lizard========================
    // 1. 狀態編碼與馬達方向常數 (與 tracker_sensor.sv 同步)
    // ========================Lizard========================
    localparam logic [2:0] S_STOP          = 3'd0; // 停止 / 障礙物煞車
    localparam logic [2:0] S_STRAIGHT      = 3'd1; // 全速直走
    localparam logic [2:0] S_SLIGHT_LEFT   = 3'd2; // 高速微左彎
    localparam logic [2:0] S_SLIGHT_RIGHT  = 3'd3; // 高速微右彎
    localparam logic [2:0] S_HARD_LEFT     = 3'd4; // 急左彎
    localparam logic [2:0] S_HARD_RIGHT    = 3'd5; // 急右彎
    localparam logic [2:0] S_RECOVER_LEFT  = 3'd6; // 脫軌原地左旋尋線
    localparam logic [2:0] S_RECOVER_RIGHT = 3'd7; // 脫軌原地右旋尋線

    // L298N 方向控制真值表 (見 Spec p.5)：{IN1, IN2} / {IN3, IN4}
    localparam logic [1:0] DIR_OFF   = 2'b00; // 慣性滑行停止 (Coast)
    localparam logic [1:0] DIR_FWD   = 2'b01; // 正轉 (Forward)
    localparam logic [1:0] DIR_BWD   = 2'b10; // 反轉 (Backward)
    localparam logic [1:0] DIR_BRAKE = 2'b11; // 電子短路煞車 (Active Brake，煞車距離更短)

    // ========================Lizard========================
    // 2. 競賽級速度可調參數 (PWM Duty 範圍: 0 ~ 1023，1023 = 100%)
    //    詳細調參方式請見 Lab.6/TUNING_GUIDE.md
    // ========================Lizard========================
    // [可調參數 #2] 直線巡航速度 (建議起始 880 ≈ 86%，追求極速可調至 950~1020)
    localparam logic [9:0] DUTY_STRAIGHT      = 10'd880;

    // [可調參數 #3, #4] 微彎差速 (維持高速的關鍵：外側幾乎不減速，內側適度降速)
    localparam logic [9:0] DUTY_SLIGHT_OUTER  = 10'd860; // 微彎外側輪 (~84%)
    localparam logic [9:0] DUTY_SLIGHT_INNER  = 10'd520; // 微彎內側輪 (~51%)

    // [可調參數 #5, #6, #7] 急彎設定 (專為雙凹字形內折彎設計)
    localparam logic       HARD_TURN_REVERSE  = 1'b1;    // 1 = 急彎時內側輪反轉(過彎極快)；0 = 內側輪低速正轉(較平順)
    localparam logic [9:0] DUTY_HARD_OUTER    = 10'd820; // 急彎外側輪 (~80%)
    localparam logic [9:0] DUTY_HARD_INNER    = 10'd550; // 急彎內側輪 (~54%，搭配 HARD_TURN_REVERSE 使用)

    // [可調參數 #8, #9] 脫軌原地旋轉尋線速度 (不宜過快，否則掃過黑線會直接飛過去)
    localparam logic [9:0] DUTY_RECOVER_OUTER = 10'd720; // 尋線正轉輪 (~70%)
    localparam logic [9:0] DUTY_RECOVER_INNER = 10'd720; // 尋線反轉輪 (~70%)

    // [可調參數 #10] 障礙物停止模式 (1 = 電子煞車急停，0 = 斷電慣性滑停)
    localparam logic       USE_ACTIVE_BRAKE   = 1'b1;

    // [可調參數 #11, #12] 左右馬達速度不均補償 (Trim)
    // Spec p.5 特別提醒兩顆直流馬達轉速可能不同：
    // 若走直線時車子「偏右」，代表左輪太快 -> 調大 LEFT_TRIM_SUB (每次加 15~30)
    // 若走直線時車子「偏左」，代表右輪太快 -> 調大 RIGHT_TRIM_SUB (每次加 15~30)
    localparam logic [9:0] LEFT_TRIM_SUB      = 10'd0;
    localparam logic [9:0] RIGHT_TRIM_SUB     = 10'd0;

    // ========================Lizard========================
    // 3. 模式對應之左右馬達方向與原始 PWM 決策
    // ========================Lizard========================
    logic [9:0] raw_left_duty, raw_right_duty;
    logic [1:0] next_l_IN, next_r_IN;

    always_comb begin
        // 預設值 (防止合成出 Latch)
        raw_left_duty  = 10'd0;
        raw_right_duty = 10'd0;
        next_l_IN      = DIR_OFF;
        next_r_IN      = DIR_OFF;

        case (mode)
            S_STOP: begin
                if (USE_ACTIVE_BRAKE) begin
                    // 電子短路煞車：IN1=IN2=1 且 ENA=100%，讓馬達反電動勢快速消耗動能
                    next_l_IN      = DIR_BRAKE;
                    next_r_IN      = DIR_BRAKE;
                    raw_left_duty  = 10'd1023;
                    raw_right_duty = 10'd1023;
                end else begin
                    // 傳統斷電滑停
                    next_l_IN      = DIR_OFF;
                    next_r_IN      = DIR_OFF;
                    raw_left_duty  = 10'd0;
                    raw_right_duty = 10'd0;
                end
            end

            S_STRAIGHT: begin
                next_l_IN      = DIR_FWD;
                next_r_IN      = DIR_FWD;
                raw_left_duty  = DUTY_STRAIGHT;
                raw_right_duty = DUTY_STRAIGHT;
            end

            S_SLIGHT_LEFT: begin
                // 左彎：左輪(內側)慢、右輪(外側)快
                next_l_IN      = DIR_FWD;
                next_r_IN      = DIR_FWD;
                raw_left_duty  = DUTY_SLIGHT_INNER;
                raw_right_duty = DUTY_SLIGHT_OUTER;
            end

            S_SLIGHT_RIGHT: begin
                // 右彎：左輪(外側)快、右輪(內側)慢
                next_l_IN      = DIR_FWD;
                next_r_IN      = DIR_FWD;
                raw_left_duty  = DUTY_SLIGHT_OUTER;
                raw_right_duty = DUTY_SLIGHT_INNER;
            end

            S_HARD_LEFT: begin
                // 急左彎：左輪(內側)反轉或極慢，右輪(外側)高速正轉
                next_l_IN      = HARD_TURN_REVERSE ? DIR_BWD : DIR_FWD;
                next_r_IN      = DIR_FWD;
                raw_left_duty  = DUTY_HARD_INNER;
                raw_right_duty = DUTY_HARD_OUTER;
            end

            S_HARD_RIGHT: begin
                // 急右彎：左輪(外側)高速正轉，右輪(內側)反轉或極慢
                next_l_IN      = DIR_FWD;
                next_r_IN      = HARD_TURN_REVERSE ? DIR_BWD : DIR_FWD;
                raw_left_duty  = DUTY_HARD_OUTER;
                raw_right_duty = DUTY_HARD_INNER;
            end

            S_RECOVER_LEFT: begin
                // 脫軌原地左旋：左輪反轉、右輪正轉，原地轉回黑線
                next_l_IN      = DIR_BWD;
                next_r_IN      = DIR_FWD;
                raw_left_duty  = DUTY_RECOVER_INNER;
                raw_right_duty = DUTY_RECOVER_OUTER;
            end

            S_RECOVER_RIGHT: begin
                // 脫軌原地右旋：左輪正轉、右輪反轉，原地轉回黑線
                next_l_IN      = DIR_FWD;
                next_r_IN      = DIR_BWD;
                raw_left_duty  = DUTY_RECOVER_OUTER;
                raw_right_duty = DUTY_RECOVER_INNER;
            end

            default: begin
                next_l_IN      = DIR_OFF;
                next_r_IN      = DIR_OFF;
                raw_left_duty  = 10'd0;
                raw_right_duty = 10'd0;
            end
        endcase
    end

    // ========================Lizard========================
    // 4. 左右輪補償 (Trim) 與安全輸出
    // ========================Lizard========================
    // 煞車狀態 (S_STOP) 不扣除 Trim，確保電子煞車滿載；行駛狀態則套用 Trim 並防止無號數下溢
    always_comb begin
        l_IN = next_l_IN;
        r_IN = next_r_IN;

        if (mode == S_STOP) begin
            left_motor  = raw_left_duty;
            right_motor = raw_right_duty;
        end else begin
            left_motor  = (raw_left_duty  > LEFT_TRIM_SUB)  ? (raw_left_duty  - LEFT_TRIM_SUB)  : 10'd0;
            right_motor = (raw_right_duty > RIGHT_TRIM_SUB) ? (raw_right_duty - RIGHT_TRIM_SUB) : 10'd0;
        end
    end
    
endmodule


//generte PWM by input frequency & duty cycle
module PWM_gen (
    input logic clk,
    input logic rst,
	input logic [31:0] freq,
    input logic [9:0] duty,
    output logic PWM
);
    logic [31:0] count_max = 100_000_000 / freq;
    logic [31:0] count_duty = count_max * duty / 1024;
    logic [31:0] count;
    
    always_ff @(posedge clk, posedge rst) begin
        if (rst) begin
            count <= 0;
            PWM <= 0;
        end else begin
            if (count >= (count_max - 32'd1)) begin
                count <= 0;
                PWM <= 0;
            end else begin
                count <= count + 1;
                // TODO: set <PWM> accordingly
                // 當計數器小於工作週期門檻時輸出高電位 1，否則輸出 0
                // 這裡直接以 ((32'd100_000_000 / freq) * {22'd0, duty}) >> 10 即時計算門檻：
                // 例如 freq = 25000 -> 週期 4000 拍，duty = 512 (50%) -> 門檻 2000，
                // 前 2000 拍輸出 1、後 2000 拍輸出 0，即為 50% PWM 波形！(>> 10 等同於除以 1024)
                if (count < (((32'd100_000_000 / freq) * {22'd0, duty}) >> 10)) begin
                    PWM <= 1'b1;
                end else begin
                    PWM <= 1'b0;
                end
            end
        end
    end
endmodule

