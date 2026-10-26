#include "cmsis_os2.h"
#include "task_ui.h"
#include "app_ui.h"

extern uint16_t adc_val[1];

void StartUiTask(void *argument)
{
  /* USER CODE BEGIN StartUiTask */
  app_ui_init();
  /* Infinite loop */
  for(;;)
  {
    
    app_ui_process(*(volatile uint16_t *)&adc_val[0]);
    osDelay(20);
  }
  /* USER CODE END StartUiTask */
}
