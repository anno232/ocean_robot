#include "app_ui.h"
#include "main.h"
#include "lcd.h"
#include "app_laser.h"
#include "bsp_encoder.h"

typedef enum {
    KEY_NONE,
    KEY_ENTER,
    KEY_UP,
    KEY_DOWN,
    KEY_LEFT,
    KEY_RIGHT
} KEY_State;

typedef enum{
    UI_HOME = 0,
    UI_LASER,
    UI_MOTOR,
    UI_SYSTEM,
    UI_ENCODER,
    UI_PAGE_COUNT
}UI_Page;

typedef enum{
    UI_COVER,
    UI_DETAIL
}UI_Level;


static UI_Page current_page = UI_HOME;
static UI_Level current_level = UI_COVER;

static uint8_t refersh_flag = 1;
static uint32_t data_tick = 0U;
static KEY_State key_candidate = KEY_NONE;
static KEY_State key_stable = KEY_NONE;
static uint32_t key_change_tick = 0U;
/* 启动后先确认松开，避免上电时按住按键直接触发。 */
static uint8_t key_armed = 0U;


static void ui_handle_key(KEY_State key);
static void ui_draw_page(void);
static void ui_draw_data(void);
static KEY_State ADC2KEY(uint16_t adc);
static KEY_State key_scan(uint16_t adc);

void app_ui_init(void){
    current_page = UI_HOME;
    current_level = UI_COVER;
    refersh_flag = 1;
    data_tick = HAL_GetTick();
    key_candidate = KEY_NONE;
    key_stable = KEY_NONE;
    key_change_tick = data_tick;
    key_armed = 0U;
}

void app_ui_process(uint16_t adc){
    KEY_State key = key_scan(adc);
    uint32_t now = HAL_GetTick();

    ui_handle_key(key);

    if(refersh_flag){
        ui_draw_page();
        ui_draw_data();
        refersh_flag = 0;
        data_tick = now;
    }

    else if((uint32_t)(now - data_tick) >= 100){
        ui_draw_data();
        data_tick = now;
    }
     
}

static void ui_handle_key(KEY_State key){
    if(current_level == UI_COVER){
        switch(key){
            case KEY_RIGHT:
                current_page = (current_page + 1) % UI_PAGE_COUNT;
                refersh_flag = 1;
                break;

            case KEY_LEFT:
                current_page = (current_page - 1 + UI_PAGE_COUNT) % UI_PAGE_COUNT;
                refersh_flag = 1;
                break;
            
            case KEY_ENTER:
                current_level = UI_DETAIL;
                refersh_flag = 1;
                break;
            
            default:
                break;

        } 
    }
    else if(key == KEY_ENTER){//暂时没有back键，直接按enter返回
        current_level = UI_COVER;
        refersh_flag = 1;
    }
}

static void ui_draw_page(void){
    LCD_Fill(0,0,LCD_W,LCD_H,BLACK);//防止上一页残留
    // uint8_t r;

    if(current_level == UI_COVER){
        const char *title;
        switch(current_page){
            case UI_HOME:
                title = "Home";

                Draw_Circle(100, 120, 40, BLUE);
                break;
            
            case UI_LASER:
                title = "Laser";
                break;
            
            case UI_MOTOR:
                title = "Motor";
                break;

            case UI_SYSTEM:
                title = "System";
                break;
            
            case UI_ENCODER:
                title = "Encoder";
                break;
            
            default:
                title = "home";
                break;
            
        } 
            LCD_ShowString(110, 20, (const uint8_t *)title,
                       WHITE, BLACK, 32, 0);
         
    }
    else{
        switch(current_page){
            case UI_HOME:
                // for(int i = 0; i<120; i++){
                //    r++; 
                // i = i > 120 ? 0 : i;
                // }    
                Draw_Circle(120, 140, 60, LIGHTBLUE);
                    
                break;
            
            case UI_LASER:
                LCD_ShowString(10, 10, (const uint8_t *)"LASER DATA",WHITE, BLACK, 16, 0);

                for(uint8_t i = 0; i < LASER_COUNT; i++){
                    uint8_t label[] = "Laser0:";
                    label[5] = '0' + i;
                    
                    LCD_ShowString(10, 50 + i * 25, label, WHITE, BLACK, 16, 0);

                }
                break;
            
            case UI_MOTOR:
                LCD_ShowString(10, 10, (const uint8_t *)"MOTOR DATA", WHITE, BLACK, 16, 0);
                break;

            case UI_SYSTEM:
                LCD_ShowString(10, 10, (const uint8_t *)"SYSTEM INFO", WHITE, BLACK, 16, 0);
                break;
            
            case UI_ENCODER:
                LCD_ShowString(10, 10, (const uint8_t *)"ENCODER DATA",WHITE, BLACK, 16, 0);

                for(uint8_t i = 0; i < ENCODER_COUNT; i++){
                    uint8_t label[] = "Encoder0:";
                    label[7] = '0' + i;
                    
                    LCD_ShowString(10, 50 + i * 25, label, WHITE, BLACK, 16, 0);

                }

                break;
            
            default:
                break;
        }
    }
}

static void ui_draw_data(void)
{
    if (current_level != UI_DETAIL)
    {
        return;
    }

    switch (current_page)
    {
    case UI_LASER:
        for (uint8_t i = 0; i < LASER_COUNT; i++)
        {
            uint16_t y = 50U + i * 25U;

            if (laser_is_online(i))
            {
                LCD_ShowIntNum(100, y, laser_get_distance(i),
                               5, WHITE, BLACK, 16);
            }
            else
            {
                LCD_ShowString(100, y, (const uint8_t *)"-----",
                               YELLOW, BLACK, 16, 0);
            }
        }
        break;
    
    case UI_ENCODER:
        for (uint8_t i = 0; i < ENCODER_COUNT; i++)
        {
            uint16_t y = 50U + i * 25U;
                LCD_ShowIntNum(100, y, (uint16_t)encoder[0][0].ecd_abs, 4 , YELLOW, BLACK, 16);
        }
        break;

    default:
        break;
    }
}

static KEY_State ADC2KEY(uint16_t adc){
    if(adc >= 65000){
        return KEY_NONE;
    }
    if(adc >= 25100 && adc <= 27700){
        return KEY_UP;
    }
    if(adc >= 11900 && adc <= 14500){
        return KEY_DOWN;
    }
      if(adc >= 38400 && adc <= 41000){
        return KEY_LEFT;
    }
      if(adc >= 50600 && adc <= 54200){
        return KEY_RIGHT;
    }
      if(adc <= 300){
        return KEY_ENTER;
    }
    /* 不在任何按键区间内，视为无按键。 */
    return KEY_NONE;
}

/* 每次 UI 循环调用；按下、松开均需要稳定 10 ms。 */
static KEY_State key_scan(uint16_t adc)
{
    KEY_State raw = ADC2KEY(adc);
    uint32_t now = HAL_GetTick();

    if (raw != key_candidate)
    {
        key_candidate = raw;
        key_change_tick = now;
    }

    if ((uint32_t)(now - key_change_tick) < 10U)
    {
        return KEY_NONE;
    }

    if (key_candidate == KEY_NONE)
    {
        key_stable = KEY_NONE;
        key_armed = 1U;
    }
    else if (key_candidate != key_stable)
    {
        key_stable = key_candidate;
        if (key_armed)
        {
            key_armed = 0U;
            return key_stable;
        }
    }

    return KEY_NONE;
}
