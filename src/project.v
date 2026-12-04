`default_nettype none
`timescale 1ns / 1ps

module tt_um_sens_temp (
    input  wire [7:0] ui_in,    // Entradas dedicadas: ui_in[0] = sw_f (0: °C, 1: °F)
    output wire [7:0] uo_out,   // Salidas dedicadas: {dp, seg[6:0]}
    input  wire [7:0] uio_in,   // IOs bidireccionales (entrada): uio_in[0] = sda_in
    output wire [7:0] uio_out,  // IOs bidireccionales (salida): {2'b00, an[3:0], scl, 1'b0}
    output wire [7:0] uio_oe,   // Habilitación de salida (1 = salida, 0 = entrada)
    input  wire       ena,      // Siempre en 1 cuando el diseño está activo
    input  wire       clk,      // Reloj del sistema (configurar a 25 MHz en info.yaml)
    input  wire       rst_n     // Reset activo en bajo
);

    // Señal interna para evitar warning de pin 'ena' sin usar
    wire _unused = &{ena, ui_in[7:1], uio_in[7:1], 1'b0};

    // Entradas mapeadas
    wire sw_f   = ui_in[0];
    wire sda_in = uio_in[0];

    // Registros de salida
    reg        reloj_tmp2_scl;
    reg        sda_drive_low;
    reg  [6:0] seg;
    reg        dp;
    reg  [3:0] an;

    // =========================================================================
    // 1. LECTURA I2C DEL SENSOR PMOD TMP2 (ADT7420)
    // =========================================================================
    localparam [7:0]   ADDR_READ = 8'h97; // Dirección 0x4B + bit lectura (1)
    localparam integer DIV_MAX   = 61;    // 25 MHz / 62 ≈ 403.2 kHz (~100.8 kHz en SCL)

    reg [5:0] clk_cnt;
    wire tick = (clk_cnt == DIV_MAX[5:0]);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            clk_cnt <= 6'd0;
        else if (tick)
            clk_cnt <= 6'd0;
        else
            clk_cnt <= clk_cnt + 6'd1;
    end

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
                            if (bit_idx == 3'd0)
                                state <= S_ACK_ADDR;
                            else
                                bit_idx <= bit_idx - 3'd1;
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
                            if (bit_idx == 3'd0)
                                state <= S_MSTR_ACK;
                            else
                                bit_idx <= bit_idx - 3'd1;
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
                            if (bit_idx == 3'd0)
                                state <= S_MSTR_NACK;
                            else
                                bit_idx <= bit_idx - 3'd1;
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
                            state          <= S_IDLE;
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

    // °C x10 = (mag * 5) >> 3
    wire [15:0] c_calc = ({3'b000, mag} * 16'd5) >> 3;
    wire [13:0] c_x10  = c_calc[13:0];

    // °F x10 = 320 +/- (mag + mag/8)
    wire [15:0]        delta = {3'b000, mag} + ({3'b000, mag} >> 3);
    wire signed [16:0] f_s   = c_neg ? (17'sd320 - $signed({1'b0, delta}))
                                     : (17'sd320 + $signed({1'b0, delta}));
    wire               f_neg = f_s[16];
    wire [16:0]        f_abs = f_neg ? (~f_s + 17'd1) : f_s;
    wire [13:0]        f_x10 = f_abs[13:0];

    wire [13:0] valor_x10 = sw_f ? f_x10 : c_x10;
    wire        disp_neg  = sw_f ? f_neg : c_neg;

    // Algoritmo Double-Dabble
    reg [15:0] bcd;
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
    // 3. MULTIPLEXADO DE DISPLAYS DE 7 SEGMENTOS
    // =========================================================================
    // A 25 MHz con contador de 14 bits: 25 MHz / 16384 / 4 ≈ 381 Hz de refresco
    reg [13:0] mux_cnt;
    reg [1:0]  sel;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mux_cnt <= 14'd0;
            sel     <= 2'd0;
        end else begin
            mux_cnt <= mux_cnt + 14'd1;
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
                an     = 4'b1110;      // AN0: Décimas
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
                    an     = 4'b0111;        // AN3: Centenas (°F >= 100.0)
                    digito = bcd[15:12];
                end else begin
                    an     = 4'b1111;        // AN3 apagado
                end
            end
        endcase
    end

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

    // =========================================================================
    // 4. ASIGNACIÓN A LOS PUERTOS FÍSICOS DE TINY TAPEOUT
    // =========================================================================
    assign uo_out  = {dp, seg};
    assign uio_out = {2'b00, an, reloj_tmp2_scl, 1'b0}; // SDA siempre saca 0 cuando uio_oe[0]=1
    assign uio_oe  = {2'b00, 4'b1111, 1'b1, sda_drive_low};

endmodule
