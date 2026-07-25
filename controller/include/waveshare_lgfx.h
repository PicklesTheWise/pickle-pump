#pragma once

#include <LovyanGFX.hpp>

class WaveshareLGFX : public lgfx::LGFX_Device {
public:
    WaveshareLGFX() {
        auto busCfg = _bus.config();
        busCfg.spi_host = SPI2_HOST;
        busCfg.spi_mode = 0;
        busCfg.freq_write = 40000000;
        busCfg.freq_read = 16000000;
        busCfg.spi_3wire = true;
        busCfg.use_lock = true;
        busCfg.dma_channel = SPI_DMA_CH_AUTO;
        busCfg.pin_sclk = 40;
        busCfg.pin_mosi = 45;
        busCfg.pin_miso = -1;
        busCfg.pin_dc = 41;
        _bus.config(busCfg);

        auto panelCfg = _panel.config();
        panelCfg.pin_cs = 42;
        panelCfg.pin_rst = 39;
        panelCfg.panel_width = 240;
        panelCfg.panel_height = 320;
        panelCfg.memory_width = 240;
        panelCfg.memory_height = 320;
        panelCfg.invert = true;
        panelCfg.offset_rotation = 0;
        _panel.config(panelCfg);

        _panel.setBus(&_bus);
        setPanel(&_panel);
    }

private:
    lgfx::Panel_ST7789 _panel;
    lgfx::Bus_SPI _bus;
};
