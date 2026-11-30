#include <SDL3/SDL_render.h>
#include <SDL3/SDL_video.h>

#include <stack>

#include "window/Window.hpp"

class SDLWindow final : public Window {
public:
    SDLWindow(DisplaySettings *settings, std::string title, int width, int height) noexcept;
    ~SDLWindow();

    double time() override;

    void swapBuffers() noexcept override;

    void setShouldRefresh() override;
    bool checkShouldRefresh() override;

    bool isMaximized() const override;
    bool isFocused() const override;
    bool isIconified() const override;

    bool isShouldClose() const override;
    void setShouldClose(bool flag) override;

    void setCursor(CursorShape shape) override;
    void setMode(WindowMode mode) override;
    WindowMode getMode() const override;
    void focus() override;
    void setTitle(const std::string& title) override;
    void setSize(int width, int height);

    void setIcon(const ImageData *image) override;

    void pushScissor(glm::vec4 area) override;
    void popScissor() override;
    void resetScissor() override;

    void setFramerate(int framerate) override;

    // todo: move somewhere
    std::unique_ptr<ImageData> takeScreenshot() override;

    [[nodiscard]] bool isValid() const;
    [[nodiscard]] SDL_Window *getSdlWindow() const;

private:
    bool isSuccessfull = true;
    bool toClose = false;
    bool fullscreen = false;

    double framerate = -1;
    double prevSwap = 0.0;

    SDL_Window *window = nullptr;
    SDL_Renderer *renderer = nullptr;
    SDL_Cursor *cursor = nullptr;
    SDL_GLContext context = nullptr;

    DisplaySettings* settings;

    std::stack<glm::vec4> scissorStack;
    glm::vec4 scissorArea {};
};