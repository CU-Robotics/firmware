#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace CUvimLimits {
constexpr std::size_t MAX_LINES = 512;
constexpr std::size_t MAX_CHARS_LINE = 128;
constexpr std::size_t VIEW_ROWS = 22;
constexpr std::size_t VIEW_COLS = 80;
constexpr std::size_t MAX_PATH = 255;
constexpr std::size_t MAX_PROMPT = 128;
}

enum class vimMode : std::uint8_t {
    OFF,
    NORMAL,
    INSERT,
    SEARCH,
    COMMAND
};

/// Zero-based file coordinates. y must hold line indices up to 511.
struct position {
    std::uint16_t x{};
    std::uint16_t y{};
};

class CUvim {
public:
    CUvim() = default;
    CUvim(const CUvim&) = delete;
    CUvim& operator=(const CUvim&) = delete;

    bool start(const char* filename);
    void processInput(char key);
    void render();
    bool end(bool force = false);

    bool active() const;
    bool modified() const;
    vimMode getMode() const;
    position getCursor() const;
    const char* status() const;

private:
    struct Line {
        // Reserve one extra byte for the null terminator.
        std::array<char, CUvimLimits::MAX_CHARS_LINE + 1> data{};
        std::uint16_t length{};
    };

    // Mode handlers
    void normal(char key);
    void insert(char key);
    void search(char key);
    void command(char key);

    // SD card operations
    bool load(const char* filename);
    bool save();
    bool saveAs(const char* filename);

    // Movement and scrolling
    void moveCursor(int dx, int dy);
    void clampCursor();
    void scroll();

    // Editing
    bool insertChar(char ch);
    bool deleteChar();
    bool backspace();
    bool splitLine();
    bool joinNextLine();

    // Search and command input
    void clearPrompt();
    bool findMatch(bool reverse);
    void executeCommand();

    // Terminal output
    void drawRows() const;
    void drawStatusBar() const;
    void drawPrompt() const;
    void drawCursor() const;

    // Document storage. Give the editor static storage duration on Teensy.
    std::array<Line, CUvimLimits::MAX_LINES> buffer{};
    std::size_t lineCount{1};
    std::array<char, CUvimLimits::MAX_PATH + 1> filename{};
    bool dirty{};
    bool finalNewline{};
    bool useCRLF{};

    // Cursor and top-left visible file position
    position cursor{};
    position viewport{};
    vimMode mode{vimMode::OFF};
    char pendingKey{};  // First key of a sequence such as gg

    // Shared prompt for / and : commands. Keep the last search for n and N.
    std::array<char, CUvimLimits::MAX_PROMPT + 1> prompt{};
    std::size_t promptLength{};
    std::array<char, CUvimLimits::MAX_PROMPT + 1> lastSearch{};
    std::array<char, CUvimLimits::VIEW_COLS + 1> statusMessage{};
};
