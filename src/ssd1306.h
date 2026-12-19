#pragma once

#include <Arduino.h>
#include <Wire.h>

#include <Tiny4kOLED_common.h>  // need DCFont

namespace ssd1306 {

template <uint8_t Addr, class Module>
class display
{
    static_assert(Module::WIDTH > 0);
    static_assert((Module::HEIGHT > 0) && (Module::HEIGHT % 8 == 0));

    static constexpr uint8_t CMD = 0x00;
    static constexpr uint8_t DTA = 0x40;

    struct {
        const DCfont *font;
        uint8_t glyph_size; // pre-calculated
    } m_font;

    // Workaround for Arduino's Wire limitation
    // Will become unneeded with proper TWI implementation
    uint8_t m_bytes_left;

    void twi_begin()
    {
        Wire.beginTransmission(Addr);
    }

    void twi_end()
    {
        auto ret = Wire.endTransmission();
        if (ret != 0) {
            // TODO: do something here
        }
    }

    void write_raw(uint8_t byte)
    {
        if (!m_bytes_left) {
            twi_end();
            twi_begin();
        }
        Wire.write(byte);
        m_bytes_left--;
    }

    void write_pgm(uint8_t cd, const uint8_t *ptr, size_t size)
    {
        while (size > 0) {
            size_t block_size = min(size, BUFFER_LENGTH-1);
            twi_begin();
            Wire.write(cd);
            for (size_t i = 0; i < block_size; i++) {
                Wire.write(pgm_read_byte(ptr++));
            }
            twi_end();
            size -= block_size;
        }
    }

    void write(uint8_t cd, const uint8_t *ptr, size_t size)
    {
        while (size > 0) {
            size_t block_size = min(size, BUFFER_LENGTH-1);
            twi_begin();
            Wire.write(cd);
            Wire.write(ptr, block_size);
            twi_end();
            ptr += block_size;
            size -= block_size;
        }
    }

    void write_data(uint8_t byte, size_t count)
    {
        while (count > 0) {
            size_t block_size = min(count, BUFFER_LENGTH-1);
            twi_begin();
            Wire.write(DTA);
            for (size_t i = 0; i < block_size; i++) {
                Wire.write(byte);
            }
            twi_end();
            count -= block_size;
        }
    }

public:
    static constexpr uint8_t WIDTH = Module::WIDTH;
    static constexpr uint8_t HEIGHT = Module::HEIGHT;
    static constexpr uint8_t PAGES = (Module::HEIGHT + 7) / 8;
    static_assert(PAGES <= 8);

    display(const DCfont *font)
    {
        setFont(font);
    }

    void begin()
    {
        static constexpr uint8_t PROGMEM init_seq[] = {
            0xAE,               // display off
            0xD9, 0xF1,         // precharge: 15/1 dclk
            0xDB, 0x20,         // vcom deselect 0.77*Vcc
            0x2E,               // scroll off
            // order according to datasheet figure 2
            0xA8, HEIGHT-1,     // multiplex
            0xD3, 0x00,         // display offset
            0x40 | 0,           // start line 0
            // 0xA0 0xC0 / A1 C8: rotate by 180°
            0xA1,               // segment remap
            0xC8,               // com scan decrement
            // A4=0 - every 2nd swapped ?
            // com pins; A5=0, A4=1 (8 pages, "alternative") or A4=0 (4 pages, "sequential")
            0xDA, 0x02 | Module::CFG_COM,
            Module::CFG_IREF[0], Module::CFG_IREF[1],   // workaround for 72x40 Iref
            0x81, 0x7F,         // contrast
            0xA4,               // display resume
            0xA6,               // normal display
            0xD5, 0x80,         // clockdiv
            0x8D, 0x14,         // charge pump enable
            //0xAF,               // display on; (initially must be off)
            0x20, 0x01          // addressing mode: vertical
        };

        // Assume Wire is already initialized
        //Wire.setClock(TWI_FREQ_HZ);
        write_pgm(CMD, init_seq, sizeof(init_seq));
    }

    template <typename... Cmd>
    void command(Cmd... cmd)
    {
        // TODO: flush instead of error to avoid buffer overflow
        //(static_assert(sizeof(Cmd) == 1), ...);
        static_assert(sizeof...(cmd) < BUFFER_LENGTH-1);
        twi_begin();
        Wire.write(CMD);
        (Wire.write(cmd), ...);
        twi_end();
    }

    // for horizontal and vertical modes only
    void set_range(
        uint8_t page_start,
        uint8_t page_end,
        uint8_t col_start,
        uint8_t col_end)
    {
        command(0x21, static_cast<uint8_t>(col_start + Module::COLUMN_OFFSET),
                      static_cast<uint8_t>(col_end + Module::COLUMN_OFFSET),
                0x22, page_start, page_end);
    }

#if 0
    void print(const font& font, uint8_t page, uint8_t col, const char *str, size_t len)
    {
        set_range(page, page + font.glyph_height - 1, col, WIDTH-1);
        size_t bytes_left = (WIDTH - col) * font.glyph_height;

        while (len-- && bytes_left) {
            size_t to_write = min(bytes_left, font.glyph_bytes);
            uint8_t spaces = font.glyph_hspace * font.glyph_height;
            uint8_t c = *str++;
            c -= font.glyph_first;
            if (c < font.glyphs_num) {
                write_pgm(DTA, font.glyphs + c * font.glyph_bytes, to_write);
                bytes_left -= to_write;
            } else {
                spaces += font.glyph_bytes;
            }
            to_write = min(bytes_left, spaces);
            write_bytes(0x00, to_write);
            bytes_left -= to_write;
        }
    }
#if 0
    void print(const font& font, uint8_t page, uint8_t col, const char *str)
    {
        set_range(page, page + font.glyph_height - 1, col, WIDTH-1);
        size_t bytes_left = (WIDTH - col) * font.glyph_height;

        for (uint8_t c; ((c = *str) != '\0') && bytes_left; str++) {
            size_t to_write = min(bytes_left, font.glyph_bytes);
            uint8_t spaces = font.glyph_hspace * font.glyph_height;
            c -= font.glyph_first;
            if (c < font.glyphs_num) {
                write_pgm(DTA, font.glyphs + c * font.glyph_bytes, to_write);
                bytes_left -= to_write;
            } else {
                spaces += font.glyph_bytes;
            }
            to_write = min(bytes_left, spaces);
            write_bytes(0x00, to_write);
            bytes_left -= to_write;
        }
    }
#endif
#endif
    void clear()
    {
        set_range(0, PAGES-1, 0, WIDTH-1);
        write_data(0x00, WIDTH*PAGES);
    }

    // reduced Tiny4kOLED API and more

    // raw data transfer
    void startData()
    {
        twi_begin();
        Wire.write(DTA);
        m_bytes_left = BUFFER_LENGTH-1;
    }

    void endData()
    {
        twi_end();
    }

    void sendData(uint8_t byte)
    {
        if (!m_bytes_left) {
            endData();
            startData();
        }
        Wire.write(byte);
        m_bytes_left--;
    }

    void sendDataPgm(const uint8_t *bytes, size_t count)
    {
        while (count > 0) {
            if (!m_bytes_left) {
                endData();
                startData();
            }
            uint8_t chunk_size = min(count, m_bytes_left);
            count -= chunk_size;
            do {
                Wire.write(pgm_read_byte(*bytes++));
            } while (--chunk_size);
        }
    }

    void repeatData(uint8_t byte, uint8_t count)
    {
        while (count > 0) {
            if (!m_bytes_left) {
                endData();
                startData();
            }
            uint8_t chunk_size = min(count, m_bytes_left);
            count -= chunk_size;
            do {
                Wire.write(byte);
            } while (--chunk_size);
        }
    }

    // end of raw data transfer

    void on()
    {
        command(0xAF);
    }

    void off()
    {
        command(0xAE);
    }

    void charge_pump_enable()
    {
        command(0x8D, 0x14);
    }

    void charge_pump_disable()
    {
        command(0x8D, 0x10);
    }

    void setFont(const DCfont *font)
    {
        m_font.font = font;
        m_font.glyph_size = font->width * font->height;
    }

    const DCfont *getFont() const
    {
        return m_font.font;
    }

    void setCursor(uint8_t x, uint8_t y)
    {
        y += 2; // temporary shift down by two pages
        set_range(y, y + m_font.font->height - 1, x, WIDTH-1); // for now just set right boundary at the end of page
    }

    void fillLength(uint8_t byte, uint8_t count)
    {
        write_data(byte, count);
    }

    // not yet implemented

    void invertOutput(bool)
    {
    }

    void print_naked(char c)
    {
        if (c < m_font.font->first || c > m_font.font->last) {
            c = '?'; // assuming '?' is in the [first, last] range
        }
        c -= m_font.font->first;

        const uint8_t *glyph = m_font.font->bitmap + c * m_font.glyph_size; // c is signed!

        // Quirky workaround for compatibility with Tiny4kOLED font format
        // With proper plain format entire glyph can be sent at once

        for (uint8_t x = 0; x < m_font.font->width; x++) {
            const uint8_t *chunk = glyph + x;
            for (uint8_t y = 0; y < m_font.glyph_size; y += m_font.font->width) {
                sendData(pgm_read_byte(chunk + y));
            }
        }
    }

    void print_naked(const char *str)
    {
        for (char c; (c = *str++);) {
            print_naked(c);
        }
    }

    void print_naked(const __FlashStringHelper *str)
    {
        const char *s = reinterpret_cast<const char *>(str);
        for (char c; (c = pgm_read_byte(s++));) {
            print_naked(c);
        }
    }

#if 1
    template <typename T>
    void print(T arg)
    {
        startData();
        print_naked(arg);
        endData();
    }
#else
    void print(char c)
    {
        startData();
        print_naked(c);
        endData();
    }
    void print(const char *str)
    {
        startData();
        print_naked(str);
        endData();
    }
    void print_pgm(const __FlashStringHelper *str)
    {
        startData();
        print_naked_pgm(str);
        endData();
    }
#endif

    #if 0
    int getCursorX()
    {
        return 0; // !!!!!
    }
    #endif

    // end if not yet implemented

    // end of Tiny4kOLED API
};

/* TODO: consider other ways for variants customization */
struct OLED_128x64 {
    static constexpr uint8_t WIDTH  = 128;
    static constexpr uint8_t HEIGHT = 64;
    static constexpr uint8_t COLUMN_OFFSET = 0;
    static constexpr uint8_t CFG_COM = 0x10;
    static constexpr uint8_t CFG_IREF[] = { 0xE3, 0xE3 }; // workaround
};

struct OLED_128x32 {
    static constexpr uint8_t WIDTH  = 128;
    static constexpr uint8_t HEIGHT = 32;
    static constexpr uint8_t COLUMN_OFFSET = 0;
    static constexpr uint8_t CFG_COM = 0x00;
    static constexpr uint8_t CFG_IREF[] = { 0xE3, 0xE3 }; // workaround
};

struct OLED_72x40 {
    static constexpr uint8_t WIDTH  = 72;
    static constexpr uint8_t HEIGHT = 40;
    static constexpr uint8_t COLUMN_OFFSET = (128 - WIDTH) / 2;
    static constexpr uint8_t CFG_COM = 0x10;

    static constexpr uint8_t CFG_IREF[] = { 0xAD, 0x10 };
};

} // namespace SSD1306
