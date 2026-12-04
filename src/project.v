`default_nettype none

`timescale 1ns / 1ps

module tt_um_sens_temp (
    input  wire       clk,                // Reloj de 100 MHz (Basys 3 - W5)
    input  wire       rst,                // Reset activo en alto (btnC - U18)
    input  wire       sw_f,               // Selector de escala: 0 = °C, 1 = °F (SW0 - V17)
    output reg        reloj_tmp2_scl,     // Pin SCL del Pmod TMP2 (JA3 - J2)
    inout  wire       bidireccional_sda,  // Pin SDA del Pmod TMP2 (JA4 - G2)
    output reg  [7:0] sal_binario_pmod2,  // Temperatura entera en °C binario (LEDs LD0 a LD7)
    output reg  [6:0] seg,                // Segmentos {CG,CF,CE,CD,CC,CB,CA}, activos en bajo
    output reg        dp,                 // Punto decimal, activo en bajo
    output reg  [3:0] an                  // Ánodos {AN3,AN2,AN1,AN0}, activos en bajo
);

    // =========================================================================
    // 1. LECTURA I2C DEL SENSOR PMOD TMP2 (ADT7420)
    // =========================================================================
    localparam [7:0] ADDR_READ = 8'h97; // Dirección 0x4B + bit lectura (1)
    localparam integer DIV_MAX = 249;   // 100 MHz / 250 = 400 kHz (100 kHz en SCL)

    reg [7:0] clk_cnt;
    wire tick = (clk_cnt == DIV_MAX);

    always @(posedge clk or posedge rst) begin
        if (rst)
            clk_cnt <= 8'd0;
        else if (tick)
            clk_cnt <= 8'd0;
        else
            clk_cnt <= clk_cnt + 1'b1;
    end

    // Control Open-Drain para bidireccional_sda
    reg sda_drive_low;
    assign bidireccional_sda = sda_drive_low ? 1'b0 : 1'bz;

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
    reg [12:0] temp_raw; // Lectura cruda de 13 bits (complemento a dos, 0.0625 °C/LSB)

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state             <= S_IDLE;
            phase             <= 2'd0;
            bit_idx           <= 3'd7;
            wait_cnt          <= 16'd0;
            reloj_tmp2_scl    <= 1'b1;
            sda_drive_low     <= 1'b0;
            msb_data          <= 8'd0;
            lsb_data          <= 8'd0;
            sal_binario_pmod2 <= 8'd0;
            temp_raw          <= 13'd0;
        end else if (tick) begin
            case (state)
                S_IDLE: begin
                    reloj_tmp2_scl <= 1'b1;
                    sda_drive_low  <= 1'b0;
                    phase          <= 2'd0;
                    if (wait_cnt == 16'd40000) begin // ~100 ms entre lecturas
                        wait_cnt <= 16'd0;
                        state    <= S_START;
                    end else begin
                        wait_cnt <= wait_cnt + 1'b1;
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
                            if (bit_idx == 3'd0)
                                state <= S_ACK_ADDR;
                            else
                                bit_idx <= bit_idx - 1'b1;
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
                        2'd2: begin reloj_tmp2_scl <= 1'b1; msb_data[bit_idx] <= bidireccional_sda; phase <= 2'd3; end
                        2'd3: begin
                            reloj_tmp2_scl <= 1'b0;
                            phase          <= 2'd0;
                            if (bit_idx == 3'd0)
                                state <= S_MSTR_ACK;
                            else
                                bit_idx <= bit_idx - 1'b1;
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
                        2'd2: begin reloj_tmp2_scl <= 1'b1; lsb_data[bit_idx] <= bidireccional_sda; phase <= 2'd3; end
                        2'd3: begin
                            reloj_tmp2_scl <= 1'b0;
                            phase          <= 2'd0;
                            if (bit_idx == 3'd0)
                                state <= S_MSTR_NACK;
                            else
                                bit_idx <= bit_idx - 1'b1;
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
                            reloj_tmp2_scl    <= 1'b1;
                            sda_drive_low     <= 1'b0;
                            phase             <= 2'd0;
                            sal_binario_pmod2 <= {msb_data[6:0], lsb_data[7]};
                            temp_raw          <= {msb_data[7:0], lsb_data[7:3]};
                            state             <= S_IDLE;
                        end
                        default: phase <= 2'd0;
                    endcase
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    // =========================================================================
    // 2. CONVERSIÓN °C A °F (x10) Y BINARIO A BCD (DOUBLE-DABBLE)
    // =========================================================================
    wire        c_neg = temp_raw[12];
    wire [12:0] mag   = c_neg ? (~temp_raw + 13'd1) : temp_raw;

    // °C x10 = mag * (10 / 16) = (mag * 5) >> 3
    wire [15:0] c_calc = ({3'b000, mag} * 16'd5) >> 3;
    wire [13:0] c_x10  = c_calc[13:0];

    // °F x10 = 320 +/- (mag * 18 / 16) = 320 +/- (mag + mag/8)
    wire [15:0]        delta = {3'b000, mag} + ({3'b000, mag} >> 3);
    wire signed [16:0] f_s   = c_neg ? (17'sd320 - $signed({1'b0, delta}))
                                     : (17'sd320 + $signed({1'b0, delta}));
    wire               f_neg = f_s[16];
    wire [16:0]        f_abs = f_neg ? (~f_s + 17'd1) : f_s;
    wire [13:0]        f_x10 = f_abs[13:0];

    // Selección entre °C (sw_f = 0) y °F (sw_f = 1)
    wire [13:0] valor_x10 = sw_f ? f_x10 : c_x10;
    wire        disp_neg  = sw_f ? f_neg : c_neg;

    // Algoritmo Double-Dabble: convierte valor_x10 (14 bits) a 4 dígitos BCD
    reg [15:0] bcd; // [15:12]=Centenas, [11:8]=Decenas, [7:4]=Unidades, [3:0]=Décimas
    integer i;
    reg [29:0] shift;

    always @(*) begin
        shift = 30'd0;
        shift[13:0] = valor_x10;

        for (i = 0; i < 14; i = i + 1) begin
            if (shift[17:14] >= 5) shift[17:14] = shift[17:14] + 3;
            if (shift[21:18] >= 5) shift[21:18] = shift[21:18] + 3;
            if (shift[25:22] >= 5) shift[25:22] = shift[25:22] + 3;
            if (shift[29:26] >= 5) shift[29:26] = shift[29:26] + 3;
            shift = shift << 1;
        end

        bcd = shift[29:14];
    end

    // =========================================================================
    // 3. MULTIPLEXADO DE DISPLAYS DE 7 SEGMENTOS (DECENAS, UNIDADES, DECIMAL)
    // =========================================================================
    reg [15:0] mux_cnt;
    reg [1:0]  sel;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            mux_cnt <= 16'd0;
            sel     <= 2'd0;
        end else begin
            mux_cnt <= mux_cnt + 16'd1;
            if (&mux_cnt)
                sel <= sel + 2'd1;
        end
    end

    reg [3:0] digito;
    reg       mostrar_guion;

    always @(*) begin
        an            = 4'b1111;
        digito        = 4'd0;
        dp            = 1'b1;
        mostrar_guion = 1'b0;

        case (sel)
            2'd0: begin
                an     = 4'b1110;      // AN0: Décimas (decimal)
                digito = bcd[3:0];
                dp     = 1'b1;
            end
            2'd1: begin
                an     = 4'b1101;      // AN1: Unidades + Punto decimal
                digito = bcd[7:4];
                dp     = 1'b0;
            end
            2'd2: begin
                an     = 4'b1011;      // AN2: Decenas
                digito = bcd[11:8];
                dp     = 1'b1;
            end
            2'd3: begin
                if (disp_neg) begin
                    an            = 4'b0111; // AN3: Signo menos (-)
                    mostrar_guion = 1'b1;
                end else if (bcd[15:12] != 4'd0) begin
                    an     = 4'b0111;        // AN3: Centenas (cuando °F >= 100.0)
                    digito = bcd[15:12];
                end else begin
                    an     = 4'b1111;        // AN3 apagado
                end
            end
        endcase
    end

    // Decodificador BCD a 7 segmentos (activo en bajo: {CG,CF,CE,CD,CC,CB,CA})
    always @(*) begin
        if (mostrar_guion) begin
            seg = 7'b0111111; // Guion (-)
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

endmodule
