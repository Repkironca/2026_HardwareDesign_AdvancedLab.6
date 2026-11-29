module tracker_sensor(
    input logic clk,
    input logic rst,
    input logic [4:0] IR_outs,
    output logic [2:0] state
);
    // TODO: Receive IR outputs and make your own policy.
    // Hint: You can use output state to change your action.

    // ========================Lizard========================
    // 1. 狀態定義與可調參數 (Parameters & State Encoding)
    // ========================Lizard========================
    // 與 motor.sv、lab6_advanced.sv 共用的 3-bit 狀態編碼 (共 8 種狀態，對應 LED[7:0] one-hot)
    localparam logic [2:0] S_STOP          = 3'd0; // 停止 (保留給頂層障礙物偵測使用)
    localparam logic [2:0] S_STRAIGHT      = 3'd1; // 全速直走
    localparam logic [2:0] S_SLIGHT_LEFT   = 3'd2; // 高速微左彎 (差速微調，維持高車速)
    localparam logic [2:0] S_SLIGHT_RIGHT  = 3'd3; // 高速微右彎 (差速微調，維持高車速)
    localparam logic [2:0] S_HARD_LEFT     = 3'd4; // 急左彎 (雙凹字形內彎 / 大曲率彎道)
    localparam logic [2:0] S_HARD_RIGHT    = 3'd5; // 急右彎 (雙凹字形內彎 / 大曲率彎道)
    localparam logic [2:0] S_RECOVER_LEFT  = 3'd6; // 脫軌尋線：向左原地旋轉回軌
    localparam logic [2:0] S_RECOVER_RIGHT = 3'd7; // 脫軌尋線：向右原地旋轉回軌

    // [可調參數 #1] 脫軌防抖延遲 (單位：100MHz clock cycles)
    // 預設 20'd300_000 = 3ms：避免黑膠帶反光或微塵造成 1~2ms 誤判全白而突然原地旋轉；
    // 超過 3ms 仍全白才真正啟動 RECOVER 原地旋轉尋線 (3ms 在車速 0.7m/s 下僅移動約 2mm)。
    localparam logic [19:0] LOST_LINE_DELAY = 20'd300_000;

    // 方向記憶常數：記錄車子「最後一次看到黑線是在左邊還是右邊」
    localparam logic DIR_LEFT  = 1'b0;
    localparam logic DIR_RIGHT = 1'b1;

    // ========================Lizard========================
    // 2. 外部 IR 訊號同步化與極性反轉 (2-FF Synchronizer)
    // ========================Lizard========================
    // HW-871 五路紅外線感測器極性 (見 Spec p.3)：
    //   白底反光 -> 輸出 HIGH (1)
    //   黑線吸光 -> 輸出 LOW  (0)
    // 因為 IR_outs 來自板外 PMOD (非同步訊號)，先過兩級 Flip-Flop 消除亞穩態 (Metastability)。
    logic [4:0] ir_sync1, ir_sync2;
    always_ff @(posedge clk, posedge rst) begin
        if (rst) begin
            ir_sync1 <= 5'b11011; // Reset 預設中間壓在黑線上 (白白黑白白)
            ir_sync2 <= 5'b11011;
        end else begin
            ir_sync1 <= IR_outs;
            ir_sync2 <= ir_sync1;
        end
    end

    // 反轉成「1 = 看到黑線，0 = 看到白底」，閱讀與寫判斷式直覺很多！
    // bit[4] = IR_out1 (最左), bit[3] = IR_out2 (內左), bit[2] = IR_out3 (正中),
    // bit[1] = IR_out4 (內右), bit[0] = IR_out5 (最右)
    logic [4:0] black;
    assign black = ~ir_sync2;

    // ========================Lizard========================
    // 3. 最後偏離方向記憶 (Last-Seen Direction Memory) & 脫軌計時器
    // ========================Lizard========================
    // 面對「雙凹字形 / 8 字形外框」賽道的高速過彎：
    // 若進彎太快不小心衝出黑線變成全白 (5'b00000)，我們靠 last_dir 知道剛剛黑線是從哪一側離開的，
    // 立刻朝該方向原地旋轉 (RECOVER)，就能在離開點原地接回黑線，不切西瓜也不迷路！
    logic        last_dir;
    logic [19:0] lost_cnt;

    always_ff @(posedge clk, posedge rst) begin
        if (rst) begin
            last_dir <= DIR_LEFT;
            lost_cnt <= 20'd0;
        end else begin
            // 只要左側感測器 (最左或內左) 單獨偵測到黑線，就記住「黑線在左邊」
            // 只要右側感測器 (最右或內右) 單獨偵測到黑線，就記住「黑線在右邊」
            // 若最外側 (bit 4 / bit 0) 觸發，優先度最高，因為代表即將脫離賽道邊緣
            if (black[4] && !black[0]) begin
                last_dir <= DIR_LEFT;
            end else if (black[0] && !black[4]) begin
                last_dir <= DIR_RIGHT;
            end else if (black[3] && !black[1]) begin
                last_dir <= DIR_LEFT;
            end else if (black[1] && !black[3]) begin
                last_dir <= DIR_RIGHT;
            end

            // 全白計時器：所有 5 顆都看不到黑線時累加，看到任何一顆黑線就立刻歸零
            if (black == 5'b00000) begin
                if (lost_cnt < LOST_LINE_DELAY) begin
                    lost_cnt <= lost_cnt + 20'd1;
                end
            end else begin
                lost_cnt <= 20'd0;
            end
        end
    end

    // ========================Lizard========================
    // 4. 循跡決策狀態機 (FSM - Combinational Next State + Sequential Register)
    // ========================Lizard========================
    // 完整涵蓋 5-bit 共 32 種可能的感測器組合，特別強化「雙相鄰感測器同時壓線」
    // (如 Spec p.2 Hint 提到的 11000 / 00011) 與 S 彎快速切換。
    logic [2:0] next_state;

    always_comb begin
        case (black)
            // --- 情境 A：正中壓線 -> 全速直走 ---
            5'b00100, // 正中 1 顆壓線 (最標準直線)
            5'b01110, // 中間 3 顆壓線 (線較粗或感測器高度較低)
            5'b11111: // 全部壓黑 (起跑標記或陰影)
                next_state = S_STRAIGHT;

            // --- 情境 B：輕微偏離 -> 高速差速微調 (維持高車速的關鍵！) ---
            5'b01100, // 內左 + 正中 (車身微微偏右，線在偏左)
            5'b01000: // 僅內左壓線
                next_state = S_SLIGHT_LEFT;

            5'b00110, // 正中 + 內右 (車身微微偏左，線在偏右)
            5'b00010: // 僅內右壓線
                next_state = S_SLIGHT_RIGHT;

            // --- 情境 C：急彎 / 雙凹內折彎 -> 強轉向 ---
            5'b10000, // 僅最左壓線 (快飛出去了，急左轉！)
            5'b11000, // 最左 + 內左 (Spec Hint 重點案例：急左彎)
            5'b11100, // 最左 + 內左 + 正中 (大角度左彎)
            5'b11110: // 左側 4 顆全壓 (極急左彎)
                next_state = S_HARD_LEFT;

            5'b00001, // 僅最右壓線 (快飛出去了，急右轉！)
            5'b00011, // 內右 + 最右 (Spec Hint 重點案例：急右彎)
            5'b00111, // 正中 + 內右 + 最右 (大角度右彎)
            5'b01111: // 右側 4 顆全壓 (極急右彎)
                next_state = S_HARD_RIGHT;

            // --- 情境 D：全白 (完全離開黑線) -> 脫軌恢復策略 ---
            5'b00000: begin
                if (lost_cnt >= LOST_LINE_DELAY) begin
                    // 確認脫軌：依據最後看到黑線的方向，原地旋轉找回黑線
                    next_state = (last_dir == DIR_LEFT) ? S_RECOVER_LEFT : S_RECOVER_RIGHT;
                end else begin
                    // 尚未超過防抖時間 (3ms 內)：維持前一個狀態，避免雜訊誤觸發
                    next_state = state;
                end
            end

            // --- 情境 E：其餘罕見/雜訊組合 (例如跳格 10100, 00101 等) ---
            // 使用左右權重優先序做安全降級處理，保證 32 種輸入都有明確定義
            default: begin
                if (black[4] && !black[0])      next_state = S_HARD_LEFT;
                else if (black[0] && !black[4]) next_state = S_HARD_RIGHT;
                else if (black[3] && !black[1]) next_state = S_SLIGHT_LEFT;
                else if (black[1] && !black[3]) next_state = S_SLIGHT_RIGHT;
                else                            next_state = S_STRAIGHT;
            end
        endcase
    end

    // 將決策結果打進暫存器，確保輸出給 motor 與 LED 的 state 乾淨無毛刺 (Glitch-free)
    always_ff @(posedge clk, posedge rst) begin
        if (rst) begin
            state <= S_STRAIGHT;
        end else begin
            state <= next_state;
        end
    end

endmodule
