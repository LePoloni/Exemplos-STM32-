# Projetos STM32

Esta coleção reúne 19 projetos STM32 criados para aulas e desenvolvimento de aplicações próprias. Todos estão configurados no STM32CubeIDE para a placa **NUCLEO-F446RE**, equipada com o microcontrolador **STM32F446RET6**.

Alguns exemplos podem ser adaptados com facilidade para a **NUCLEO-F401RE** (STM32F401RE) quando usam periféricos disponíveis nas duas placas. Para a adaptação, revise a configuração do microcontrolador, a pinagem e os clocks no STM32CubeMX e valide o funcionamento na placa de destino.

## Projetos

| Projeto | Descrição |
| --- | --- |
| [Template_STM32F446RE](./Template_STM32F446RE/) | Projeto-base para iniciar aplicações na NUCLEO-F446RE. |
| [Template_Clock](./Template_Clock/) | Exemplo de configuração dos clocks do microcontrolador. |
| [Template_Interrupcoes](./Template_Interrupcoes/) | Exemplo de configuração e tratamento de interrupções. |
| [Template_CAD](./Template_CAD/) | Leitura de sinais analógicos com o conversor analógico-digital (ADC). |
| [Template_CAD_DMA](./Template_CAD_DMA/) | Aquisição de amostras do ADC com transferência por DMA. |
| [Template_Wahtchdog](./Template_Wahtchdog/) | Configuração e recarga do watchdog independente (IWDG). |
| [Template_Display_OLED_SSD1306](./Template_Display_OLED_SSD1306/) | Controle de um display OLED com controlador SSD1306. |
| [Template_NeoPixel](./Template_NeoPixel/) | Controle de LEDs endereçáveis NeoPixel. |
| [Template_LCD_TFT_paralelo](./Template_LCD_TFT_paralelo/) | Controle de um display LCD TFT por interface paralela. |
| [Template_LCD_TFT_SPI](./Template_LCD_TFT_SPI/) | Controle de um display LCD TFT por interface SPI. |
| [Template_LCD_TFT_SPI_FFT](./Template_LCD_TFT_SPI_FFT/) | Cálculo de FFT em um exemplo com display LCD TFT via SPI. |
| [Template_LCD_TFT_SPI_MPU6050](./Template_LCD_TFT_SPI_MPU6050/) | Leitura do sensor MPU6050 em um exemplo com display LCD TFT via SPI. |
| [Template_LCD_TFT_SPI_SDCard](./Template_LCD_TFT_SPI_SDCard/) | Integração de um cartão SD com um display LCD TFT via SPI. |
| [Template_LCD_TFT_SDCard_Camera](./Template_LCD_TFT_SDCard_Camera/) | Integração de câmera, cartão SD e display LCD TFT. |
| [Template_CAMERA_DCMI_LCD_TFT_TOUCH_SPI](./Template_CAMERA_DCMI_LCD_TFT_TOUCH_SPI/) | Captura de imagens da câmera OV7670 via DCMI e exibição em um LCD TFT com touch via SPI. |
| [Template_USB_DEVICE_CDC](./Template_USB_DEVICE_CDC/) | Dispositivo USB CDC que funciona como porta serial virtual. |
| [Template_USB_DEVICE_HID](./Template_USB_DEVICE_HID/) | Exemplo de dispositivo USB da classe HID. |
| [Template_USB_HOST_HID](./Template_USB_HOST_HID/) | Exemplo de host USB para periféricos da classe HID. |
| [Template_USB_HOSC_MSC](./Template_USB_HOSC_MSC/) | Exemplo de host USB para dispositivos de armazenamento em massa (MSC). |

## Requisitos
- STM32CubeIDE versão 1.15.0
- Firmware STM32F4 versão 1.28.0

## Como compilar
Abra o projeto no STM32CubeIDE e clique em "Build".

## Como baixar os projetos individualmente
1 - Copiar a URL do projeto desejado
2 - Abrir o site https://downgit.github.io/, colar a url e clicar em download

## Licença
MIT
