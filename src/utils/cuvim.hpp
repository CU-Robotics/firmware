#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

/// @brief Fixed-size buffer and terminal viewport capacity limits for CUvim.
namespace CUvimLimits {
/// @brief Maximum number of lines stored in the document buffer.
constexpr std::size_t MAX_LINES = 512;
/// @brief Maximum number of characters per line (excluding the null terminator).
constexpr std::size_t MAX_CHARS_LINE = 128;
/// @brief Number of document rows visible in the terminal viewport.
constexpr std::size_t VIEW_ROWS = 22;
/// @brief Number of character columns in the terminal viewport.
constexpr std::size_t VIEW_COLS = 80;
/// @brief Maximum file path length (excluding the null terminator).
constexpr std::size_t MAX_PATH = 255;
/// @brief Maximum search or command prompt length (excluding the null terminator).
constexpr std::size_t MAX_PROMPT = 128;
}

/// @brief Operating modes of the CUvim editor.
enum class vimMode : std::uint8_t {
    OFF,     ///< Editor is inactive.
    NORMAL,  ///< Normal navigation and keybinding mode.
    INSERT,  ///< Text insertion and editing mode.
    SEARCH,  ///< Search prompt input mode (`/`).
    COMMAND  ///< Command-line prompt input mode (`:`).
};

/// @brief Zero-based 2D document or viewport coordinates.
/// @note `y` must hold line indices up to `CUvimLimits::MAX_LINES - 1` (511).
struct position {
    /// @brief Zero-based column index.
    std::uint16_t x{};
    /// @brief Zero-based line (row) index.
    std::uint16_t y{};
};

/// @brief Lightweight modal text editor for viewing and editing SD card files over a serial terminal.
/// @note Owns large fixed-size buffers in-place; give `CUvim` instances static storage duration on Teensy.
class CUvim {
public:
    /// @brief Construct an inactive editor instance with empty buffers.
    CUvim() = default;
    /// @brief Copy construction is disabled due to the large fixed-size document buffer.
    CUvim(const CUvim&) = delete;
    /// @brief Copy assignment is disabled due to the large fixed-size document buffer.
    CUvim& operator=(const CUvim&) = delete;

    /// @brief Start an editing session for the specified file on the SD card.
    /// @param filename Null-terminated path to the file to open or create.
    /// @return `true` if the editing session started successfully, `false` otherwise.
    bool start(const char* filename);

    /// @brief Process a single input character according to the current editor mode.
    /// @param key Input character received from the terminal stream.
    void processInput(char key);

    /// @brief Render the visible document rows, status bar, prompt, and cursor to the terminal.
    void render();

    /// @brief End the active editing session and transition to `vimMode::OFF`.
    /// @param force If `true`, close even when unsaved modifications exist; if `false`, refuse to close a dirty buffer.
    /// @return `true` if the session was closed, `false` if blocked by unsaved changes.
    bool end(bool force = false);

    /// @brief Check whether an editing session is currently active.
    /// @return `true` if the editor mode is not `vimMode::OFF`, `false` otherwise.
    bool active() const;

    /// @brief Check whether the document buffer has unsaved modifications.
    /// @return `true` if the buffer has been modified since the last load or save, `false` otherwise.
    bool modified() const;

    /// @brief Get the current operating mode of the editor.
    /// @return Current `vimMode` value.
    vimMode getMode() const;

    /// @brief Get the current cursor coordinates in the document.
    /// @return Zero-based cursor `position` (`x` = column, `y` = line).
    position getCursor() const;

    /// @brief Get the current status message string.
    /// @return Null-terminated status message string.
    const char* status() const;

private:
    /// @brief Fixed-capacity storage for a single line of text in the document buffer.
    struct Line {
        /// @brief Character buffer reserving one extra byte for the null terminator.
        std::array<char, CUvimLimits::MAX_CHARS_LINE + 1> data{};
        /// @brief Current number of characters in the line (excluding the null terminator).
        std::uint16_t length{};
    };

    // Mode handlers
    /// @brief Handle an input key while in `vimMode::NORMAL`.
    /// @param key Input character to process.
    void normal(char key);

    /// @brief Handle an input key while in `vimMode::INSERT`.
    /// @param key Input character to process.
    void insert(char key);

    /// @brief Handle an input key while in `vimMode::SEARCH`.
    /// @param key Input character to process.
    void search(char key);

    /// @brief Handle an input key while in `vimMode::COMMAND`.
    /// @param key Input character to process.
    void command(char key);

    // SD card operations
    /// @brief Load a file from the SD card into the document buffer.
    /// @param filename Null-terminated path of the file to load.
    /// @return `true` if the file was loaded or initialized within buffer limits, `false` on error.
    bool load(const char* filename);

    /// @brief Save the document buffer to the currently active `filename` on the SD card.
    /// @return `true` if the file was written successfully, `false` on error.
    bool save();

    /// @brief Save the document buffer to a new path on the SD card and update `filename`.
    /// @param filename Null-terminated destination file path.
    /// @return `true` if the file was written successfully, `false` on error.
    bool saveAs(const char* filename);

    // Movement and scrolling
    /// @brief Move the cursor by a relative column and line offset, clamped to valid bounds.
    /// @param dx Signed column delta (negative = left, positive = right).
    /// @param dy Signed line delta (negative = up, positive = down).
    void moveCursor(int dx, int dy);

    /// @brief Clamp the cursor coordinates to valid line and column bounds for the current mode and buffer.
    void clampCursor();

    /// @brief Adjust `viewport` so the cursor remains within the visible terminal area.
    void scroll();

    // Editing
    /// @brief Insert a character at the current cursor position.
    /// @param ch Character to insert.
    /// @return `true` if inserted, `false` if the line has reached `CUvimLimits::MAX_CHARS_LINE`.
    bool insertChar(char ch);

    /// @brief Delete the character at the current cursor position.
    /// @return `true` if a character was deleted, `false` otherwise.
    bool deleteChar();

    /// @brief Delete the character before the cursor, joining with the previous line when at column zero.
    /// @return `true` if the buffer was modified, `false` if at the start of the buffer or line capacity prevented joining.
    bool backspace();

    /// @brief Split the current line at the cursor position to insert a line break.
    /// @return `true` if the line was split, `false` if the buffer has reached `CUvimLimits::MAX_LINES`.
    bool splitLine();

    /// @brief Append the next line onto the current line and remove the next line.
    /// @return `true` if the lines were joined, `false` if on the last line or combined length exceeds `CUvimLimits::MAX_CHARS_LINE`.
    bool joinNextLine();

    // Search and command input
    /// @brief Clear the shared search/command prompt buffer.
    void clearPrompt();

    /// @brief Search the buffer for `lastSearch` and move the cursor to the next match.
    /// @param reverse If `false`, search forward; if `true`, search backward.
    /// @return `true` if a match was found, `false` otherwise.
    bool findMatch(bool reverse);

    /// @brief Parse and execute the command currently stored in `prompt`.
    void executeCommand();

    // Terminal output
    /// @brief Render the visible document lines within `viewport` to the terminal.
    void drawRows() const;

    /// @brief Render the status bar (e.g., mode, filename, modified indicator, and cursor position).
    void drawStatusBar() const;

    /// @brief Render the bottom prompt/message line (`prompt` in search/command modes, or `statusMessage`).
    void drawPrompt() const;

    /// @brief Position the terminal cursor at the active document or prompt coordinates.
    void drawCursor() const;

    // Document storage
    /// @brief Fixed-capacity array of document lines. Give the editor static storage duration on Teensy.
    std::array<Line, CUvimLimits::MAX_LINES> buffer{};
    /// @brief Number of active lines currently stored in `buffer` (at least 1).
    std::size_t lineCount{1};
    /// @brief Null-terminated path of the file currently associated with the buffer.
    std::array<char, CUvimLimits::MAX_PATH + 1> filename{};
    /// @brief Whether the buffer has unsaved modifications.
    bool dirty{};
    /// @brief Whether the loaded/saved file includes a trailing newline at the end of the last line.
    bool finalNewline{};
    /// @brief Whether to preserve and write CRLF line endings instead of LF.
    bool useCRLF{};

    // Cursor and viewport state
    /// @brief Current zero-based cursor coordinates within the document.
    position cursor{};
    /// @brief Zero-based document coordinates of the top-left visible character in the viewport.
    position viewport{};
    /// @brief Current active mode of the editor.
    vimMode mode{vimMode::OFF};
    /// @brief First key of a pending multi-key sequence (such as `gg`), or 0 if none.
    char pendingKey{};

    // Prompt and status buffers
    /// @brief Shared null-terminated buffer for `/` search and `:` command input.
    std::array<char, CUvimLimits::MAX_PROMPT + 1> prompt{};
    /// @brief Number of active characters currently in `prompt` (excluding the null terminator).
    std::size_t promptLength{};
    /// @brief Null-terminated last search pattern preserved for repeat searches (`n` and `N`).
    std::array<char, CUvimLimits::MAX_PROMPT + 1> lastSearch{};
    /// @brief Null-terminated status or diagnostic message shown on the bottom line.
    std::array<char, CUvimLimits::VIEW_COLS + 1> statusMessage{};
};
