`default_nettype none
`timescale 1ns / 1ps

module tt_um_sens_temp (
    input  wire [7:0] ui_in,    // ui_in[0] = sw_f (0: °C, 1: °F)
    output wire [7:0] uo_out,   // {dp, seg[6:0]}
    input  wire [7:0] uio_in,   // uio_in[0] = sda_in
    output wire [7:0] uio_out,  // {2'b00, an[3:0], scl, 1'b0}
    output wire [7:0] uio_oe,   // 1 = salida, 0 = entrada
    input  wire       ena,
    input  wire       clk,      // 25 MHz
    input  wire       rst_n
);

    wire _unused = &{ena, ui_in[7:1], uio_in[7:1], 1'b0};

    wire sw_f   = ui_in[0];
    wire sda_in = uio_in[0];

    reg        reloj_tmp2_scl;
    reg        sda_drive_low;
    reg  [6:0] seg;
    reg        dp;
    reg  [3:0] an;

    // =========================================================================
    // 1. BASE DE TIEMPOS (~400 kHz desde reloj de 25 MHz)
    // =========================================================================
    localparam [7:0] ADDR_READ = 8'h97;
    reg [6:0] clk_cnt;
    wire tick = (clk_cnt == 7'd124);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            clk_cnt <= 7'd0;
        else if (tick)
            clk_cnt <= 7'd0;
        else
            clk_cnt <= clk_cnt + 7'd1;
    end

    // =========================================================================
    // 2. LECTURA I2C DEL SENSOR PMOD TMP2
    // =========================================================================
    localparam [3:0]
        S_IDLE      = 4'd0,
        S_START     = 4'd1,
        S_SEND_ADDR = 4'd2,
        S_ACK_ADDR  = 4'd3,
        S_READ_MSB  = 4'd4,
        S_MSTR_ACK  = 4'd5,
        S_READ_LSB  = 4'd6,
        S_MSTR_NACK = 4'd7,
        S_STOP      = 4'd8;

    reg [3:0]  state;
    reg [1:0]  phase;
    reg [2:0]  bit_idx;
    reg [15:0] wait_cnt;
    reg [7:0]  msb_data;
    reg [7:0]  lsb_data;
    reg [12:0] temp_raw;
    reg        new_sample;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            phase          <= 2'd0;
            bit_idx        <= 3'd7;
            wait_cnt       <= 16'd0;
            reloj_tmp2_scl <= 1'b1;
            sda_drive_low  <= 1'b0;
            msb_data       <= 8'd0;
            lsb_data       <= 8'd0;
            temp_raw       <= 13'd0;
            new_sample     <= 1'b0;
        end else begin
            new_sample <= 1'b0;
            if (tick) begin
                case (state)
                    S_IDLE: begin
                        reloj_tmp2_scl <= 1'b1;
                        sda_drive_low  <= 1'b0;
                        phase          <= 2'd0;
                        if (wait_cnt == 16'd40000) begin
                            wait_cnt <= 16'd0;
                            state    <= S_START;
                        end else begin
                            wait_cnt <= wait_cnt + 16'd1;
                        end
                    end

                    S_START: begin
                        case (phase)
                            2'd0: begin reloj_tmp2_scl <= 1'b1; sda_drive_low <= 1'b0; phase <= 2'd1; end
                            2'd1: begin reloj_tmp2_scl <= 1'b1; sda_drive_low <= 1'b1; phase <= 2'd2; end
                            2'd2: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b1; phase <= 2'd0; bit_idx <= 3'd7; state <= S_SEND_ADDR; end
                            default: phase <= 2'd0;
                        endcase
                    end

                    S_SEND_ADDR: begin
                        case (phase)
                            2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= ~ADDR_READ[bit_idx]; phase <= 2'd1; end
                            2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                            2'd2: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd3; end
                            2'd3: begin
                                reloj_tmp2_scl <= 1'b0;
                                phase          <= 2'd0;
                                if (bit_idx == 3'd0) state <= S_ACK_ADDR;
                                else bit_idx <= bit_idx - 3'd1;
                            end
                        endcase
                    end

                    S_ACK_ADDR: begin
                        case (phase)
                            2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b0; phase <= 2'd1; end
                            2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                            2'd2: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd3; end
                            2'd3: begin reloj_tmp2_scl <= 1'b0; phase <= 2'd0; bit_idx <= 3'd7; state <= S_READ_MSB; end
                        endcase
                    end

                    S_READ_MSB: begin
                        case (phase)
                            2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b0; phase <= 2'd1; end
                            2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                            2'd2: begin reloj_tmp2_scl <= 1'b1; msb_data[bit_idx] <= sda_in; phase <= 2'd3; end
                            2'd3: begin
                                reloj_tmp2_scl <= 1'b0;
                                phase          <= 2'd0;
                                if (bit_idx == 3'd0) state <= S_MSTR_ACK;
                                else bit_idx <= bit_idx - 3'd1;
                            end
                        endcase
                    end

                    S_MSTR_ACK: begin
                        case (phase)
                            2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b1; phase <= 2'd1; end
                            2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                            2'd2: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd3; end
                            2'd3: begin reloj_tmp2_scl <= 1'b0; phase <= 2'd0; bit_idx <= 3'd7; state <= S_READ_LSB; end
                        endcase
                    end

                    S_READ_LSB: begin
                        case (phase)
                            2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b0; phase <= 2'd1; end
                            2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                            2'd2: begin reloj_tmp2_scl <= 1'b1; lsb_data[bit_idx] <= sda_in; phase <= 2'd3; end
                            2'd3: begin
                                reloj_tmp2_scl <= 1'b0;
                                phase          <= 2'd0;
                                if (bit_idx == 3'd0) state <= S_MSTR_NACK;
                                else bit_idx <= bit_idx - 3'd1;
                            end
                        endcase
                    end

                    S_MSTR_NACK: begin
                        case (phase)
                            2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b0; phase <= 2'd1; end
                            2'd1: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd2; end
                            2'd2: begin reloj_tmp2_scl <= 1'b1; phase <= 2'd3; end
                            2'd3: begin reloj_tmp2_scl <= 1'b0; phase <= 2'd0; state <= S_STOP; end
                        endcase
                    end

                    S_STOP: begin
                        case (phase)
                            2'd0: begin reloj_tmp2_scl <= 1'b0; sda_drive_low <= 1'b1; phase <= 2'd1; end
                            2'd1: begin reloj_tmp2_scl <= 1'b1; sda_drive_low <= 1'b1; phase <= 2'd2; end
                            2'd2: begin
                                reloj_tmp2_scl <= 1'b1;
                                sda_drive_low  <= 1'b0;
                                phase          <= 2'd0;
                                temp_raw       <= {msb_data[7:0], lsb_data[7:3]};
                                new_sample     <= 1'b1;
                                state          <= S_IDLE;
                            end
                            default: phase <= 2'd0;
                        endcase
                    end

                    default: state <= S_IDLE;
                endcase
            end
        end
    end

    // =========================================================================
    // 3. ESCALAMIENTO °C / °F (SIN MULTIPLICADOR HARDWARE: SUMAS Y DESPLAZAMIENTO)
    // =========================================================================
    wire        c_neg = temp_raw[12];
    wire [12:0] mag   = c_neg ? (~temp_raw + 13'd1) : temp_raw;

    // mag * 5 / 8 = ((mag << 2) + mag) >> 3  (ahorra celda multiplicadora)
    wire [14:0] mag_x5 = {mag, 2'b00} + {2'b00, mag};
    wire [11:0] c_x10  = mag_x5[14:3];

    // mag * 9 / 8 = mag + (mag >> 3)
    wire [13:0] delta  = {1'b0, mag} + {4'b0000, mag[12:3]};
    wire        f_neg  = c_neg && (delta > 14'd320);
    wire [12:0] f_x10  = c_neg ? (f_neg ? (delta[12:0] - 13'd320) : (13'd320 - delta[12:0]))
                               : (13'd320 + delta[12:0]);

    wire [12:0] valor_x10 = sw_f ? f_x10 : {1'b0, c_x10};
    wire        disp_neg  = sw_f ? f_neg : c_neg;

    // =========================================================================
    // 4. CONVERSOR BINARIO A BCD SECUENCIAL (13 CICLOS - ULTRA COMPACTO)
    // =========================================================================
    reg [15:0] bcd;
    reg [28:0] bcd_shift;
    reg [3:0]  bcd_cnt;
    reg        bcd_busy;
    reg        sw_f_prev;

    wire [3:0] d0 = (bcd_shift[16:13] >= 4'd5) ? (bcd_shift[16:13] + 4'd3) : bcd_shift[16:13];
    wire [3:0] d1 = (bcd_shift[20:17] >= 4'd5) ? (bcd_shift[20:17] + 4'd3) : bcd_shift[20:17];
    wire [3:0] d2 = (bcd_shift[24:21] >= 4'd5) ? (bcd_shift[24:21] + 4'd3) : bcd_shift[24:21];
    wire [3:0] d3 = (bcd_shift[28:25] >= 4'd5) ? (bcd_shift[28:25] + 4'd3) : bcd_shift[28:25];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bcd       <= 16'd0;
            bcd_shift <= 29'd0;
            bcd_cnt   <= 4'd0;
            bcd_busy  <= 1'b0;
            sw_f_prev <= 1'b0;
        end else begin
            sw_f_prev <= sw_f;
            if (new_sample || (sw_f != sw_f_prev)) begin
                bcd_shift <= {16'd0, valor_x10};
                bcd_cnt   <= 4'd13;
                bcd_busy  <= 1'b1;
            end else if (bcd_busy) begin
                if (bcd_cnt == 4'd0) begin
                    bcd      <= bcd_shift[28:13];
                    bcd_busy <= 1'b0;
                end else begin
                    bcd_shift <= {d3, d2, d1, d0, bcd_shift[12:0]} << 1;
                    bcd_cnt   <= bcd_cnt - 4'd1;
                end
            end
        end
    end

    // =========================================================================
    // 5. MULTIPLEXADO DE DISPLAYS DE 7 SEGMENTOS (REUTILIZA CONTADOR DE TIEMPO)
    // =========================================================================
    // wait_cnt[9:8] cambia cada 256 ticks (~640 us) -> barrido completo ~390 Hz
    wire [1:0] sel = wait_cnt[9:8];

    reg [3:0] digito;
    reg       mostrar_guion;

    always @(*) begin
        an            = 4'b1111;
        digito        = 4'd0;
        dp            = 1'b1;
        mostrar_guion = 1'b0;

        case (sel)
            2'd0: begin an = 4'b1110; digito = bcd[3:0];  dp = 1'b1; end
            2'd1: begin an = 4'b1101; digito = bcd[7:4];  dp = 1'b0; end
            2'd2: begin an = 4'b1011; digito = bcd[11:8]; dp = 1'b1; end
            2'd3: begin
                if (disp_neg) begin
                    an            = 4'b0111;
                    mostrar_guion = 1'b1;
                end else if (bcd[15:12] != 4'd0) begin
                    an     = 4'b0111;
                    digito = bcd[15:12];
                end
            end
        endcase
    end

    always @(*) begin
        if (mostrar_guion) begin
            seg = 7'b0111111;
        end else begin
            case (digito)
                4'd0:    seg = 7'b1000000;
                4'd1:    seg = 7'b1111001;
                4'd2:    seg = 7'b0100100;
                4'd3:    seg = 7'b0110000;
                4'd4:    seg = 7'b0011001;
                4'd5:    seg = 7'b0010010;
                4'd6:    seg = 7'b0000010;
                4'd7:    seg = 7'b1111000;
                4'd8:    seg = 7'b0000000;
                4'd9:    seg = 7'b0010000;
                default: seg = 7'b1111111;
            endcase
        end
    end

    // =========================================================================
    // 6. SALIDAS DE TINY TAPEOUT
    // =========================================================================
    assign uo_out  = {dp, seg};
    assign uio_out = {2'b00, an, reloj_tmp2_scl, 1'b0};
    assign uio_oe  = {2'b00, 4'b1111, 1'b1, sda_drive_low};

endmodule
