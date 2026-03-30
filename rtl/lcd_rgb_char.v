

module  lcd_rgb_char(
    input              sys_clk ,
    input              sys_rst_n ,

    input      [1:0]   key     ,
    input              touch_key,
    output     reg         ldpc_en,
    output     reg [1:0]   led     ,
    
    //RGB LCD接口 
    output             lcd_hs  ,       //LCD 行同步信�?
    output             lcd_vs  ,       //LCD 场同步信�?
    output             lcd_de  ,       //LCD 数据输入使能
    inout      [23:0]  lcd_rgb ,       //LCD RGB565颜色数据
    output             lcd_bl  ,       //LCD 背光控制信号
    output             lcd_rst,        //LCD 复位
    output             lcd_clk         //LCD 采样时钟
);
    
//wire define    
wire  [15:0]  lcd_id    ;    //LCD屏ID
wire          lcd_pclk  ;    //LCD像素时钟
              
wire  [10:0]  pixel_xpos;    //当前像素点横坐标
wire  [10:0]  pixel_ypos;    //当前像素点纵坐标
wire  [10:0]  h_disp    ;    //LCD屏水平分辨率
wire  [10:0]  v_disp    ;    //LCD屏垂直分辨率
wire  [23:0]  pixel_data;    //像素数据
wire  [23:0]  lcd_rgb_o ;    //输出的像素数�?
wire  [23:0]  lcd_rgb_i ;    //输入的像素数�?

reg  [5:0]   noise_scale;

//*****************************************************
//**                    main code
//*****************************************************
wire locked;
wire clk_100Mhz;
wire rst_n_100m = sys_rst_n & locked;  // 100MHz 域复位：PLL 锁定前保持复位

 pll pll_inst
   (
    // Clock out ports
    .clk_out1(clk_100Mhz),     // output clk_out1
    // Status and control signals
    .reset(~sys_rst_n), // 【修复】PLL reset 高有效，sys_rst_n 低有效，需取反！
    .locked(locked),       // output locked
   // Clock in ports
    .clk_in1(sys_clk)      // input clk_in1
);
//像素数据方向切换
assign lcd_rgb = lcd_de ?  lcd_rgb_o :  {24{1'bz}};
assign lcd_rgb_i = lcd_rgb;

//读LCD ID模块
rd_id u_rd_id(
    .clk          (sys_clk  ),
    .rst_n        (sys_rst_n),
    .lcd_rgb      (lcd_rgb_i),
    .lcd_id       (lcd_id   )
    );    

//时钟分频模块    
clk_div u_clk_div(
    .clk           (sys_clk  ),
    .rst_n         (sys_rst_n),
    .lcd_id        (lcd_id   ),
    .lcd_pclk      (lcd_pclk )
    );    
//----------------------------------
//Key scan with counter detect
wire			key_flag;
wire	[2:0]	key_value;

wire    [2:0]   keys = {~touch_key, key[1:0]};
key_counter_scan		
#(
	.KEY_WIDTH	(3)
)
u_key_counter_scan
(
	//global
	.clk				(sys_clk),
	.rst_n				(sys_rst_n),
	
	//key interface
	.key_data			(keys),		
	
	//user interface
	.key_flag			(key_flag),
	.key_value			(key_value)	
);
reg	[2:0]	key_value_r;
always@(posedge sys_clk or negedge sys_rst_n)
begin
	if(!sys_rst_n)
    	key_value_r <= 4'b1111;
    else
    	begin
        key_value_r[2] <= (key_flag & key_value[2]) ? ~key_value_r[2] : key_value_r[2];
        key_value_r[1] <= (key_flag & key_value[1]) ? ~key_value_r[1] : key_value_r[1];
        key_value_r[0] <= (key_flag & key_value[0]) ? ~key_value_r[0] : key_value_r[0];
        end
end
// -------------------------------------------------------------------------
// 按键控制逻辑：使用消抖后�? key_flag 脉冲�? key_value
// -------------------------------------------------------------------------
always @(posedge sys_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) begin
        noise_scale <= 6'h00;
        ldpc_en <=1'b0;
        led <= 2'b00;
    end
    else if (key_flag) begin // 检测到按键生效脉冲
        if (key_value[0]) begin // KEY0 按下: 增加噪声
            if (noise_scale < 6'd20)
                noise_scale <= noise_scale + 1'b1;
            else
                noise_scale <= 6'd20;
            led[0] <= ~led[0]; 
        end
        else if (key_value[1]) begin // KEY1 按下: 减少噪声
            if (noise_scale > 6'd0)
                noise_scale <= noise_scale - 1'b1;
            led[1] <= ~led[1];
        end
        else if (key_value[2] ) begin
            ldpc_en <= ~ldpc_en;
        end
    end
end

//LCD显示模块    
lcd_display u_lcd_display(
    .lcd_pclk       (lcd_pclk  ),
    .clk_100Mhz     (clk_100Mhz),
    .rst_n          (rst_n_100m),  // 使用 PLL locked 门控后的复位
    .pixel_xpos     (pixel_xpos),
    .pixel_ypos     (pixel_ypos),
    .pixel_data     (pixel_data),
    .noise_scale    (noise_scale),
    .ldpc_en        (ldpc_en),
    .key_flag       (key_flag)
    );    

//LCD驱动模块
lcd_driver u_lcd_driver(
    .lcd_pclk      (lcd_pclk  ),
    .rst_n         (sys_rst_n ),
    .lcd_id        (lcd_id    ),
    .pixel_data    (pixel_data),
    .pixel_xpos    (pixel_xpos),
    .pixel_ypos    (pixel_ypos),
    .h_disp        (h_disp    ),
    .v_disp        (v_disp    ),

    .lcd_de        (lcd_de    ),
    .lcd_hs        (lcd_hs    ),
    .lcd_vs        (lcd_vs    ),
    .lcd_bl        (lcd_bl    ),
    .lcd_clk       (lcd_clk   ),
    .lcd_rst       (lcd_rst   ),
    .lcd_rgb       (lcd_rgb_o )
    );

endmodule


module key_counter_scan
    #(
        parameter	KEY_WIDTH = 4
    )
    (
        //global clock
        input 							clk,
        input 							rst_n,
        
        //key interface
        input 		[KEY_WIDTH-1:0] 	key_data,
        
        //user interface
        output 	reg						key_flag,
        output	reg	[KEY_WIDTH-1:0]		key_value	//H Valid
    );

    //-----------------------------------
    //Register key_data for compare
    reg	[KEY_WIDTH-1:0]	key_data_r;
    always @(posedge clk or negedge rst_n)
    begin
        if(!rst_n)
            key_data_r <= {KEY_WIDTH{1'b1}};
        else
            key_data_r <= key_data;
    end


    //-----------------------------------
    //Delay for 20ms
    localparam DELAY_TOP = 20'd1000_000;
    //localparam DELAY_TOP = 20'd1000;		//Just for test
    reg	[19:0]	delay_cnt;
    //-----------------------------------
    //Key scan via counter detect.
    always @(posedge clk or negedge rst_n)
    begin
        if(!rst_n)	
            delay_cnt <= 0;
        else 
            begin
            if((key_data == key_data_r) && (key_data != {KEY_WIDTH{1'b1}}))	//20ms counter jitter
                begin
                if(delay_cnt < DELAY_TOP)
                    delay_cnt <= delay_cnt + 1'b1;
                else
                    delay_cnt <= DELAY_TOP;
                end
            else
                delay_cnt <= 0;
            end
    end


    //-----------------------------------
    //the complete of key_data capture
    wire	key_trigger = (delay_cnt == DELAY_TOP - 1'b1) ? 1'b1 : 1'b0;
        
    //-----------------------------------
    //output the valid key_value via key_trigger
    always@(posedge clk or negedge rst_n)
    begin
        if(!rst_n)
            key_value <= {KEY_WIDTH{1'b0}};
        else if(key_trigger)
            key_value <= ~key_data_r;
        else
            key_value <= key_value;
    end

    //---------------------------------
    //Lag 1 clock for valid read enable 
    always@(posedge clk or negedge rst_n)
    begin
        if(!rst_n)
            key_flag <= 0;
        else
            key_flag <= key_trigger;
    end

endmodule
