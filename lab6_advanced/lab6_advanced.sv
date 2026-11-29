module lab6_advanced(
    input logic clk,
    input logic rst,
    input logic IR_out1,    // far-left
    input logic IR_out2,    // inner-left  
    input logic IR_out3,    // center
    input logic IR_out4,    // inner-right
    input logic IR_out5,    // far-right
    input logic echo,
    output logic trig,
    output logic IN1,
    output logic IN2,
    output logic IN3,
    output logic IN4,
    output logic left_pwm,  // ENA
    output logic right_pwm, // ENB

    output logic [6:0] DISPLAY,
    output logic [3:0] DIGIT,
    output logic [15:0] LED
    // You may modify or add more input/ouput yourself.
);
    logic rst_de, rst_op;
    debounce de(.clk(clk), .pb(rst), .pb_debounced(rst_de));
    one_pulse op(.clk(clk), .pb_in(rst_de), .pb_out(rst_op));
    
    // We have connected the tracker_sensor, sonic_top, and motor modules in the template file for you.
    // TODO: control the motors with the information you get from ultrasonic sensor and 5-way track sensor.
    logic [2:0] state;      // output of track_sensor
    logic [2:0] mode;       // input of motor
    logic [19:0] distance;  // output of sonic_top
    
    tracker_sensor A(
        .clk(clk),
        .rst(rst_op),
        .IR_outs({IR_out1, IR_out2, IR_out3, IR_out4, IR_out5}),
        .state(state)
    );

    sonic_top B(
        .clk(clk), 
        .rst(rst_op), 
        .echo(echo), 
        .trig(trig),
        .distance(distance)
    );

    motor C(
        .clk(clk),
        .rst(rst_op),
        .mode(mode),
        .pwm({left_pwm, right_pwm}),
        .l_IN({IN1, IN2}),
        .r_IN({IN3, IN4})
    );

    // ========================Lizard========================
    // 1. 頂層可調參數與狀態常數 (Parameters & Constants)
    // ========================Lizard========================
    localparam logic [2:0] S_STOP = 3'd0; // 障礙物煞車停止狀態

    // [可調參數 #13, #14, #15] 超音波避障遲滯區間 (單位：cm)
    // Spec 規定障礙物會放在車前 >= 30cm 處，且絕不能撞到，移除後需恢復行駛。
    // 使用遲滯比較 (Hysteresis)：
    //   - 距離 <= STOP_DIST_CM (22cm) 且 >= MIN_VALID_DIST_CM (2cm) -> 進入停止
    //   - 必須等距離 >= RESUME_DIST_CM (27cm) 或超過測距範圍 (0cm) -> 才恢復行駛
    // 這樣可以避免車子停在臨界距離附近時，因超音波 +-1cm 跳動而「抽搐前進」撞到障礙物！
    localparam logic [19:0] MIN_VALID_DIST_CM = 20'd2;  // 濾除上電初始 0cm 與極近雜訊
    localparam logic [19:0] STOP_DIST_CM      = 20'd22; // 觸發急停距離 (cm)
    localparam logic [19:0] RESUME_DIST_CM    = 20'd27; // 障礙物移除後恢復行駛距離 (cm)

    // [可調參數 #16] 估算時速校正係數 (單位：0.01 km/h，代表 100% PWM 滿載時的車速)
    // 因為這台車沒有輪速編碼器 (Encoder)，七段顯示器是量測左右輪實際 PWM 佔空比換算「估算時速」。
    // 預設 16'd240 = 2.40 km/h (約 67 cm/s，一般 TT 馬達 2WD 滿載速度)。
    // 實測時可用碼表測車子跑 1 公尺直線的秒數 t，換算 360 / t 填入此處即可精準校正！
    localparam logic [15:0] MAX_SPEED_KMH_X100 = 16'd240;

    // ========================Lizard========================
    // 2. 超音波避障判斷 (Hysteresis Obstacle Detector) & 決策仲裁
    // ========================Lizard========================
    // 最高優先權原則：只要偵測到前方有障礙物，無視循跡感測器直接切入 S_STOP！
    logic obstacle_detected;

    always_ff @(posedge clk, posedge rst_op) begin
        if (rst_op) begin
            obstacle_detected <= 1'b0;
        end else begin
            if (!obstacle_detected) begin
                // 行駛中：距離落於 [2cm, STOP_DIST_CM] 時觸發停止
                if ((distance >= MIN_VALID_DIST_CM) && (distance <= STOP_DIST_CM)) begin
                    obstacle_detected <= 1'b1;
                end
            end else begin
                // 已停止中：必須等障礙物移開到 >= RESUME_DIST_CM (或超距回傳 0) 才恢復行駛
                if ((distance >= RESUME_DIST_CM) || (distance == 20'd0)) begin
                    obstacle_detected <= 1'b0;
                end
            end
        end
    end

    // 最終傳給 motor 的 present_state (mode)：避障優先於循跡
    assign mode = obstacle_detected ? S_STOP : state;

    // ========================Lizard========================
    // 3. LED 狀態顯示 (One-Hot present_state + 感測器即時除錯燈)
    // ========================Lizard========================
    // LED[7:0]   : present_state (mode) 的 One-Hot 顯示！
    //              LED[0] = S_STOP         (障礙物停止)
    //              LED[1] = S_STRAIGHT     (全速直走)
    //              LED[2] = S_SLIGHT_LEFT  (高速微左)
    //              LED[3] = S_SLIGHT_RIGHT (高速微右)
    //              LED[4] = S_HARD_LEFT    (急左彎)
    //              LED[5] = S_HARD_RIGHT   (急右彎)
    //              LED[6] = S_RECOVER_LEFT (脫軌左旋尋線)
    //              LED[7] = S_RECOVER_RIGHT(脫軌右旋尋線)
    // LED[9:8]   : 保留為 0 (當作視覺分隔線，讓你一眼區分狀態區與感測器區)
    // LED[10]    : 障礙物偵測指示燈 (亮 = 超音波看到障礙物)
    // LED[15:11] : 五路紅外線狀態 (亮 = 看到黑線，由左到右對應實體感測器 IR_out1 ~ IR_out5)
    assign LED[7:0]   = (8'b0000_0001 << mode);
    assign LED[9:8]   = 2'b00;
    assign LED[10]    = obstacle_detected;
    assign LED[15:11] = ~{IR_out1, IR_out2, IR_out3, IR_out4, IR_out5};

    // ========================Lizard========================
    // 4. 即時 PWM 佔空比量測 & 估算時速計算 (差速運動學 v_center = (v_L + v_R) / 2)
    // ========================Lizard========================
    // 不更動 TA 的 motor 介面，直接在頂層量測 left_pwm / right_pwm 在一個 PWM 週期
    // (25kHz -> 100MHz / 25000 = 4000 個 clock cycles = 40us) 內維持 HIGH 的拍數。
    // 這樣無論你在 motor.sv 怎麼調速，七段顯示器都會自動連動更新！
    logic [11:0] pwm_win_cnt;      // 視窗計數器：0 ~ 3999
    logic [11:0] left_hi_acc;      // 左輪當前視窗 HIGH 拍數累計
    logic [11:0] right_hi_acc;     // 右輪當前視窗 HIGH 拍數累計
    logic [11:0] left_hi_latched;  // 左輪上一週期鎖存值 (0 ~ 4000)
    logic [11:0] right_hi_latched; // 右輪上一週期鎖存值 (0 ~ 4000)

    always_ff @(posedge clk, posedge rst_op) begin
        if (rst_op) begin
            pwm_win_cnt      <= 12'd0;
            left_hi_acc      <= 12'd0;
            right_hi_acc     <= 12'd0;
            left_hi_latched  <= 12'd0;
            right_hi_latched <= 12'd0;
        end else begin
            if (pwm_win_cnt == 12'd3999) begin
                left_hi_latched  <= left_hi_acc  + {11'd0, left_pwm};
                right_hi_latched <= right_hi_acc + {11'd0, right_pwm};
                left_hi_acc      <= 12'd0;
                right_hi_acc     <= 12'd0;
                pwm_win_cnt      <= 12'd0;
            end else begin
                left_hi_acc  <= left_hi_acc  + {11'd0, left_pwm};
                right_hi_acc <= right_hi_acc + {11'd0, right_pwm};
                pwm_win_cnt  <= pwm_win_cnt  + 12'd1;
            end
        end
    end

    // 根據左右輪方向 ({IN1,IN2}, {IN3,IN4}) 與量測到的 PWM 拍數計算車身質心前進速度：
    //   - 正轉 (2'b01)：速度為 +hi_latched
    //   - 反轉 (2'b10)：速度為 -hi_latched (原地旋轉時兩輪抵銷，質心時速為 0.00 km/h)
    //   - 停止/煞車    ：速度為 0
    logic signed [13:0] v_left_signed, v_right_signed, v_sum_signed;
    logic [12:0]        avg_fwd_cnt;    // 車身質心等效前進拍數 (0 ~ 4000)
    logic [31:0]        speed_calc;
    logic [13:0]        speed_kmh_x100; // 顯示數值：0000 ~ 9999 (單位 0.01 km/h，例如 0206 = 2.06 km/h)

    always_comb begin
        // 1) 左輪有號速度
        if ({IN1, IN2} == 2'b01)      v_left_signed = $signed({2'b00, left_hi_latched});
        else if ({IN1, IN2} == 2'b10) v_left_signed = -$signed({2'b00, left_hi_latched});
        else                          v_left_signed = 14'sd0;

        // 2) 右輪有號速度
        if ({IN3, IN4} == 2'b01)      v_right_signed = $signed({2'b00, right_hi_latched});
        else if ({IN3, IN4} == 2'b10) v_right_signed = -$signed({2'b00, right_hi_latched});
        else                          v_right_signed = 14'sd0;

        // 3) 兩輪相加取平均 (若總和為負或停止，取 0)
        v_sum_signed = v_left_signed + v_right_signed;
        if ((mode == S_STOP) || (v_sum_signed <= 14'sd0)) begin
            avg_fwd_cnt = 13'd0;
        end else begin
            avg_fwd_cnt = v_sum_signed[13:1]; // 除以 2
        end

        // 4) 換算為 0.01 km/h：avg_fwd_cnt * MAX_SPEED_KMH_X100 / 4000
        //    用定點數 (x * 131 + 262144) >> 19 近似除以 4000 (131 / 524288 ≈ 1 / 4002，含四捨五入)
        speed_calc     = (({19'd0, avg_fwd_cnt} * {16'd0, MAX_SPEED_KMH_X100}) * 32'd131 + 32'd262144) >> 19;
        speed_kmh_x100 = speed_calc[13:0];
    end

    // ========================Lizard========================
    // 5. 七段顯示器掃描與解碼 (直接內建於頂層，符合 Spec 不附帶 clock_divider 規定)
    // ========================Lizard========================
    // 將 4 位十進位估算時速 (單位 0.01 km/h) 拆成千、百、十、個位數
    // 例如 2.06 km/h -> speed_kmh_x100 = 206 -> 顯示 "0206"
    logic [3:0] bcd_d3, bcd_d2, bcd_d1, bcd_d0;
    always_comb begin
        bcd_d3 = (speed_kmh_x100 / 14'd1000) % 14'd10;
        bcd_d2 = (speed_kmh_x100 / 14'd100)  % 14'd10;
        bcd_d1 = (speed_kmh_x100 / 14'd10)   % 14'd10;
        bcd_d0 =  speed_kmh_x100             % 14'd10;
    end

    // 使用 19-bit 計數器的最高兩位 [18:17] 作為 4 位數動態掃描切換 (約 190Hz/位，無閃爍感)
    // 全同步於 100MHz clk，避免產生衍生時脈 (Derived Clock) 的時序警告
    logic [18:0] disp_scan_cnt;
    always_ff @(posedge clk, posedge rst_op) begin
        if (rst_op) begin
            disp_scan_cnt <= 19'd0;
        end else begin
            disp_scan_cnt <= disp_scan_cnt + 19'd1;
        end
    end

    logic [3:0] current_digit_val;
    always_comb begin
        case (disp_scan_cnt[18:17])
            2'b00: begin
                DIGIT             = 4'b1110; // 最右位 (AN0，0.01 km/h)
                current_digit_val = bcd_d0;
            end
            2'b01: begin
                DIGIT             = 4'b1101; // 右二位 (AN1，0.1 km/h)
                current_digit_val = bcd_d1;
            end
            2'b10: begin
                DIGIT             = 4'b1011; // 左二位 (AN2，1 km/h)
                current_digit_val = bcd_d2;
            end
            2'b11: begin
                DIGIT             = 4'b0111; // 最左位 (AN3，10 km/h)
                current_digit_val = bcd_d3;
            end
        endcase
    end

    // Basys3 七段顯示器為 Active-Low (0 = 亮, 1 = 滅)，順序為 {CG, CF, CE, CD, CC, CB, CA}
    always_comb begin
        case (current_digit_val)
            4'd0:    DISPLAY = 7'b1000000;
            4'd1:    DISPLAY = 7'b1111001;
            4'd2:    DISPLAY = 7'b0100100;
            4'd3:    DISPLAY = 7'b0110000;
            4'd4:    DISPLAY = 7'b0011001;
            4'd5:    DISPLAY = 7'b0010010;
            4'd6:    DISPLAY = 7'b0000010;
            4'd7:    DISPLAY = 7'b1111000;
            4'd8:    DISPLAY = 7'b0000000;
            4'd9:    DISPLAY = 7'b0010000;
            default: DISPLAY = 7'b1111111;
        endcase
    end

endmodule