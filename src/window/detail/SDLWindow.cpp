#include "window/Window.hpp"

#include <GL/glew.h>

#define SDL_MAIN_HANDLED
#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>

#include <algorithm>
#include <stack>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_set>
#include <vector>

#include "debug/Logger.hpp"
#include "graphics/core/ImageData.hpp"
#include "graphics/core/Texture.hpp"
#include "sdl_keycodes.hpp"
#include "settings.hpp"
#include "util/ObjectsKeeper.hpp"
#include "util/platform.hpp"
#include "window/input.hpp"

static debug::Logger logger("window");

static std::unordered_set<std::string> supported_gl_extensions;

static void init_gl_extensions_list() {
    GLint numExtensions = 0;
    glGetIntegerv(GL_NUM_EXTENSIONS, &numExtensions);

    for (GLint i = 0; i < numExtensions; ++i) {
        const char *ext = reinterpret_cast<const char *>(glGetStringi(GL_EXTENSIONS, i));
        if (ext) {
            supported_gl_extensions.insert(ext);
        }
    }
}

[[maybe_unused]]
static bool is_gl_extension_supported(const char *extension) {
    if (!extension || !*extension) {
        return false;
    }
    return supported_gl_extensions.find(extension) != supported_gl_extensions.end();
}

#ifndef __APPLE__
static const char* gl_error_name(int error) {
    switch (error) {
        case GL_DEBUG_TYPE_ERROR: return "ERROR";
        case GL_DEBUG_TYPE_DEPRECATED_BEHAVIOR: return "DEPRECATED_BEHAVIOR";
        case GL_DEBUG_TYPE_UNDEFINED_BEHAVIOR: return "UNDEFINED_BEHAVIOR";
        case GL_DEBUG_TYPE_PORTABILITY: return "PORTABILITY";
        case GL_DEBUG_TYPE_PERFORMANCE: return "PERFORMANCE";
        case GL_DEBUG_TYPE_OTHER: return "OTHER";
    }
    return "UNKNOWN";
}

static const char* gl_severity_name(int severity) {
    switch (severity) {
        case GL_DEBUG_SEVERITY_LOW: return "LOW";
        case GL_DEBUG_SEVERITY_MEDIUM: return "MEDIUM";
        case GL_DEBUG_SEVERITY_HIGH: return "HIGH";
        case GL_DEBUG_SEVERITY_NOTIFICATION: return "NOTIFICATION";
    }
    return "UNKNOWN";
}

static void GLAPIENTRY gl_message_callback(
    GLenum source,
    GLenum type,
    GLuint id,
    GLenum severity,
    GLsizei length,
    const GLchar* message,
    const void* userParam
) {
    if (severity == GL_DEBUG_SEVERITY_NOTIFICATION) {
        return;
    }
    if (!ENGINE_DEBUG_BUILD && severity != GL_DEBUG_SEVERITY_HIGH) {
        return;
    }
    logger.warning() << "GL:" << gl_error_name(type) << ":"
              << gl_severity_name(severity) << ": " << message;
}
#endif

static bool initialize_gl(int width, int height) {
    glewExperimental = GL_TRUE;

    GLenum glewErr = glewInit();
    if (glewErr != GLEW_OK) {
        if (glewErr == GLEW_ERROR_NO_GLX_DISPLAY) {
            // see issue #240
            logger.warning()
                << "glewInit() returned GLEW_ERROR_NO_GLX_DISPLAY; ignored";
        } else {
            logger.error() << "failed to initialize GLEW:\n"
                           << glewGetErrorString(glewErr);
            return false;
        }
    }

    init_gl_extensions_list();

#ifndef __APPLE__
    if (is_gl_extension_supported("GL_KHR_debug")) {
        glEnable(GL_DEBUG_OUTPUT);
        glDebugMessageCallback(gl_message_callback, nullptr);
    }
#endif

    glViewport(0, 0, width, height);
    glClearColor(0.0f, 0.0f, 0.0f, 1);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    GLint maxTextureSize[1] {static_cast<GLint>(Texture::MAX_RESOLUTION)};
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, maxTextureSize);
    if (maxTextureSize[0] > 0) {
        Texture::MAX_RESOLUTION = maxTextureSize[0];
        logger.info() << "max texture size is " << Texture::MAX_RESOLUTION;
    }

    const GLubyte* vendor = glGetString(GL_VENDOR);
    const GLubyte* renderer = glGetString(GL_RENDERER);
    logger.info() << "GL Vendor: " << reinterpret_cast<const char*>(vendor);
    logger.info() << "GL Renderer: " << reinterpret_cast<const char*>(renderer);

    int version = SDL_GetVersion();
    logger.info() << "SDL: " << SDL_VERSIONNUM_MAJOR(version) << "."
                  << SDL_VERSIONNUM_MINOR(version) << "."
                  << SDL_VERSIONNUM_MICRO(version);
    return true;
}

/// @brief Log SDL error if the call failed
static bool check_sdl(bool success, const char* action) {
    if (!success) {
        logger.error() << "failed to " << action << ": " << SDL_GetError();
    }
    return success;
}

inline constexpr short KEYS_BUFFER_SIZE = 1036;
inline constexpr short MOUSE_KEYS_OFFSET = 1024;

static SDL_Cursor* standard_cursors[static_cast<int>(CursorShape::LAST) + 1] = {};

class BaseInput : public Input {
public:
    std::vector<uint> codepoints;
    int scroll = 0;

    void onKeyCallback(int key, bool pressed) {
        bool prevPressed = keys[key];
        keys[key] = pressed;
        frames[key] = currentFrame;
        if (pressed && !prevPressed) {
            const auto& callbacks = keyCallbacks.find(static_cast<Keycode>(key));
            if (callbacks != keyCallbacks.end()) {
                callbacks->second.notify();
            }
        }
        if (pressed && key < MOUSE_KEYS_OFFSET) {
            pressedKeys.push_back(static_cast<Keycode>(key));
        }
    }

    void onMouseCallback(int button, bool pressed) {
        int key = button + MOUSE_KEYS_OFFSET;
        onKeyCallback(key, pressed);
    }

    bool isCursorLocked() const override {
        return cursorLocked;
    }

    void setCursorPosition(double xpos, double ypos) {
        if (cursorDrag) {
            delta.x += xpos - cursor.x;
            delta.y += ypos - cursor.y;
        } else {
            cursorDrag = true;
        }
        cursor.x = xpos;
        cursor.y = ypos;
    }

    Bindings& getBindings() override {
        return bindings;
    }

    const Bindings& getBindings() const override {
        return bindings;
    }

    ObserverHandler addKeyCallback(Keycode key, InputCallback callback) override {
        return keyCallbacks[key].add(std::move(callback));
    }

    ObserverHandler addMouseCallback(Mousecode button, InputCallback callback) override {
        return addKeyCallback(
            static_cast<Keycode>(MOUSE_KEYS_OFFSET + static_cast<int>(button)),
            std::move(callback)
        );
    }

    const std::vector<Keycode>& getPressedKeys() const override {
        return pressedKeys;
    }

    const std::vector<uint>& getCodepoints() const override {
        return codepoints;
    }

    CursorState getCursor() const override {
        return {isCursorLocked(), cursor, delta};
    }

    int getScroll() override {
        return scroll;
    }

    bool pressed(Keycode key) const override {
        int keycode = static_cast<int>(key);
        if (keycode < 0 || keycode >= KEYS_BUFFER_SIZE) {
            return false;
        }
        return keys[keycode];
    }
    bool jpressed(Keycode keycode) const override {
        return pressed(keycode) &&
               frames[static_cast<int>(keycode)] == currentFrame;
    }

    bool clicked(Mousecode code) const override {
        return pressed(
            static_cast<Keycode>(MOUSE_KEYS_OFFSET + static_cast<int>(code))
        );
    }
    bool jclicked(Mousecode code) const override {
        return clicked(code) &&
               frames[static_cast<int>(code) + MOUSE_KEYS_OFFSET] ==
                   currentFrame;
    }

    void simulateKey(Keycode key, bool pressed) override {
        onKeyCallback(static_cast<int>(key), pressed);
    }

    void simulateClick(int button, bool pressed) override {
        onMouseCallback(static_cast<int>(button), pressed);
    }

    void simulateCursorPos(double xpos, double ypos) override {
        setCursorPosition(xpos, ypos);
    }
    
    void simulateCodepoint(uint codepoint) override {
        codepoints.push_back(codepoint);
    }
protected:
    uint currentFrame = 0;
    uint frames[KEYS_BUFFER_SIZE] {};
    std::vector<Keycode> pressedKeys;
    Bindings bindings;
    bool keys[KEYS_BUFFER_SIZE] {};
    std::unordered_map<Keycode, util::HandlersList<>> keyCallbacks;
    bool cursorLocked = false;
    bool cursorDrag = false;
    glm::vec2 delta {};
    glm::vec2 cursor {};
};

class SDLWindow;

class SDLInput : public BaseInput {
public:
    SDLInput(SDL_Window* window) : window(window) {
    }

    /// @brief Set window object receiving events
    void setHandler(SDLWindow* handler) {
        this->handler = handler;
    }

    void pollEvents(bool waitForRefresh) override {
        delta.x = 0.0f;
        delta.y = 0.0f;
        scroll = 0;
        currentFrame++;
        codepoints.clear();
        pressedKeys.clear();
        processEvents(waitForRefresh);

        for (auto& [_, binding] : bindings.getAll()) {
            if (!binding.enabled) {
                binding.state = false;
                continue;
            }
            binding.justChanged = false;
    
            bool newstate = false;
            switch (binding.type) {
                case InputType::KEYBOARD:
                    newstate = pressed(static_cast<Keycode>(binding.code));
                    break;
                case InputType::MOUSE:
                    newstate = clicked(static_cast<Mousecode>(binding.code));
                    break;
            }
    
            if (newstate) {
                if (!binding.state) {
                    binding.state = true;
                    binding.justChanged = true;
                    binding.onactived.notify();
                }
            } else {
                if (binding.state) {
                    binding.state = false;
                    binding.justChanged = true;
                }
            }
        }
    }

    const char* getClipboardText() const override {
        char* text = SDL_GetClipboardText();
        clipboard = text ? text : "";
        SDL_free(text);
        return clipboard.c_str();
    }

    void setClipboardText(const char* text) override {
        check_sdl(SDL_SetClipboardText(text), "set clipboard text");
    }

    void toggleCursor() override {
        cursorDrag = false;
        check_sdl(
            SDL_SetWindowRelativeMouseMode(window, !cursorLocked),
            "change relative mouse mode"
        );
        cursorLocked = !cursorLocked;
    }

    /// @brief Move virtual cursor while the real one is locked
    void moveLockedCursor(float dx, float dy) {
        delta.x += dx;
        delta.y += dy;
        cursor.x += dx;
        cursor.y += dy;
    }

    void releaseMouseButtons() {
        for (auto button : MOUSECODES_ALL) {
            if (clicked(button)) {
                onMouseCallback(static_cast<int>(button), false);
            }
        }
    }
private:
    SDL_Window* window;
    SDLWindow* handler = nullptr;
    /// @brief Keeps the string returned by getClipboardText alive
    mutable std::string clipboard;

    void processEvents(bool waitForRefresh);
};
static_assert(!std::is_abstract<SDLInput>());

class SDLWindow : public Window {
public:
    SDLInput& input;
    DisplaySettings* settings;

    SDLWindow(
        SDLInput& sdlInput,
        SDL_Window* window,
        SDL_GLContext context,
        DisplaySettings* settings,
        int width,
        int height
    )
        : Window({width, height}),
          input(sdlInput),
          settings(settings),
          window(window),
          context(context) {
    }

    ~SDLWindow() {
        for (auto& cursor : standard_cursors) {
            SDL_DestroyCursor(cursor);
            cursor = nullptr;
        }
        SDL_GL_DestroyContext(context);
        SDL_DestroyWindow(window);
        SDL_Quit();
    }

    double time() override {
        return SDL_GetTicksNS() / static_cast<double>(SDL_NS_PER_SECOND);
    }

    void swapBuffers() override {
        SDL_GL_SwapWindow(window);
        resetScissor();
        if (framerate > 0) {
            auto elapsedTime = time() - prevSwap;
            auto frameTime = 1.0 / framerate;
            if (elapsedTime < frameTime) {
                platform::sleep(
                    static_cast<size_t>((frameTime - elapsedTime) * 1000)
                );
            }
        }
        prevSwap = time();
    }

    void setShouldRefresh() override {
        shouldRefresh = true;
    }

    bool checkShouldRefresh() override {
        if (shouldRefresh) {
            shouldRefresh = false;
            return true;
        }
        return false;
    }

    bool isMaximized() const override {
        return SDL_GetWindowFlags(window) & SDL_WINDOW_MAXIMIZED;
    }

    bool isFocused() const override {
        return SDL_GetWindowFlags(window) & SDL_WINDOW_INPUT_FOCUS;
    }

    bool isIconified() const override {
        return SDL_GetWindowFlags(window) & SDL_WINDOW_MINIMIZED;
    }

    bool isShouldClose() const override {
        return shouldClose;
    }

    void setShouldClose(bool flag) override {
        shouldClose = flag;
    }

    void setCursor(CursorShape shape) override {
        if (cursor == shape) {
            return;
        }
        cursor = shape;
        auto sdlCursor = standard_cursors[static_cast<int>(shape)];
        if (sdlCursor == nullptr) {
            // shape is not supported by the platform
            sdlCursor = SDL_GetDefaultCursor();
        }
        SDL_SetCursor(sdlCursor);
    }

    void setMode(WindowMode mode) override {
        if (input.isCursorLocked()) {
            input.toggleCursor();
        }

        const auto prevMode = Window::mode;
        Window::mode = mode;

        if (prevMode == WindowMode::WINDOWED && mode != WindowMode::WINDOWED) {
            if (isMaximized()) {
                SDL_RestoreWindow(window);
                SDL_SyncWindow(window);
            }
            SDL_GetWindowPosition(window, &posX, &posY);
        }

        const SDL_DisplayID display = SDL_GetPrimaryDisplay();
        if (mode == WindowMode::FULLSCREEN) {
            check_sdl(
                SDL_SetWindowFullscreenMode(
                    window, SDL_GetDesktopDisplayMode(display)
                ),
                "set fullscreen mode"
            );
            check_sdl(SDL_SetWindowFullscreen(window, true), "enter fullscreen");
        } else {
            SDL_SetWindowFullscreen(window, false);
            SDL_SyncWindow(window);

            const bool windowed = mode == WindowMode::WINDOWED;
            SDL_SetWindowBordered(window, windowed);
            SDL_SetWindowResizable(window, windowed);

            SDL_Rect area {
                posX, posY, settings->width.get(), settings->height.get()
            };
            if (!windowed) {
                check_sdl(
                    SDL_GetDisplayBounds(display, &area), "get display bounds"
                );
            }
            SDL_SetWindowSize(window, area.w, area.h);
            SDL_SetWindowPosition(window, area.x, area.y);
        }
        SDL_SyncWindow(window);
        updateSize();

        float xPos, yPos;
        SDL_GetMouseState(&xPos, &yPos);
        input.setCursorPosition(xPos, yPos);
    }

    WindowMode getMode() const override {
        return mode;
    }

    void focus() override {
        SDL_RaiseWindow(window);
    }

    void setTitle(const std::string& title) override {
        SDL_SetWindowTitle(window, title.c_str());
    }

    void setIcon(const ImageData* image) override {
        if (image == nullptr) {
            // SDL is not able to reset window icon
            return;
        }
        const int width = image->getWidth();
        const int height = image->getHeight();
        SDL_Surface* surface = SDL_CreateSurfaceFrom(
            width, height, SDL_PIXELFORMAT_RGBA32, image->getData(), width * 4
        );
        if (!check_sdl(surface != nullptr, "create icon surface")) {
            return;
        }
        check_sdl(SDL_SetWindowIcon(window, surface), "set window icon");
        SDL_DestroySurface(surface);
    }

    /// @brief Synchronize size with the actual window size
    void updateSize() {
        int width = 0;
        int height = 0;
        SDL_GetWindowSize(window, &width, &height);
        if (width && height && !isIconified()) {
            setSize(width, height);
        }
        resetScissor();
        setShouldRefresh();
    }

    void setSize(int width, int height) {
        glViewport(0, 0, width, height);
        size = {width, height};

        if (mode == WindowMode::WINDOWED && !isMaximized()) {
            settings->width.set(width);
            settings->height.set(height);
        }
    }

    void pushScissor(glm::vec4 area) override {
        if (scissorStack.empty()) {
            glEnable(GL_SCISSOR_TEST);
        }
        scissorStack.push(scissorArea);
    
        area.z += glm::ceil(area.x);
        area.w += glm::ceil(area.y);
    
        area.x = glm::max(area.x, scissorArea.x);
        area.y = glm::max(area.y, scissorArea.y);
    
        area.z = glm::min(area.z, scissorArea.z);
        area.w = glm::min(area.w, scissorArea.w);
    
        if (area.z < 0.0f || area.w < 0.0f) {
            glScissor(0, 0, 0, 0);
        } else {
            glScissor(
                area.x,
                size.y - area.w,
                std::max(0, static_cast<int>(glm::ceil(area.z - area.x))),
                std::max(0, static_cast<int>(glm::ceil(area.w - area.y)))
            );
        }
        scissorArea = area;
    }

    void resetScissor() override {
        scissorArea = glm::vec4(0.0f, 0.0f, size.x, size.y);
        scissorStack = std::stack<glm::vec4>();
        glDisable(GL_SCISSOR_TEST);
    }

    void popScissor() override {
        if (scissorStack.empty()) {
            logger.warning() << "extra Window::popScissor call";
            return;
        }
        glm::vec4 area = scissorStack.top();
        scissorStack.pop();
        if (area.z < 0.0f || area.w < 0.0f) {
            glScissor(0, 0, 0, 0);
        } else {
            glScissor(
                area.x,
                size.y - area.w,
                std::max(0, static_cast<int>(area.z - area.x)),
                std::max(0, static_cast<int>(area.w - area.y))
            );
        }
        if (scissorStack.empty()) {
            glDisable(GL_SCISSOR_TEST);
        }
        scissorArea = area;
    }

    std::unique_ptr<ImageData> takeScreenshot() override {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        auto data = std::make_unique<ubyte[]>(size.x * size.y * 3);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, size.x, size.y, GL_RGB, GL_UNSIGNED_BYTE, data.get());
        return std::make_unique<ImageData>(
            ImageFormat::RGB888, size.x, size.y, data.release()
        );
    }

    void setFramerate(int framerate) override {
        if ((framerate != -1) != (this->framerate != -1)) {
            SDL_GL_SetSwapInterval(framerate == -1 ? 1 : 0);
        }
        this->framerate = framerate;
    }

    void onEvent(const SDL_Event& event);
private:
    SDL_Window* window;
    SDL_GLContext context;
    CursorShape cursor = CursorShape::ARROW;
    int framerate = -1;
    std::stack<glm::vec4> scissorStack;
    glm::vec4 scissorArea {};
    double prevSwap = 0.0;
    int posX = 0;
    int posY = 0;
    bool shouldRefresh = true;
    bool shouldClose = false;
};
static_assert(!std::is_abstract<SDLWindow>());

static Mousecode convert_mouse_button(int button) {
    switch (button) {
        case SDL_BUTTON_LEFT: return Mousecode::BUTTON_1;
        case SDL_BUTTON_RIGHT: return Mousecode::BUTTON_2;
        case SDL_BUTTON_MIDDLE: return Mousecode::BUTTON_3;
    }
    // side buttons are numbered from 4 in SDL and from 3 in the engine
    if (button >= SDL_BUTTON_X1 &&
        button - 1 <= static_cast<int>(Mousecode::BUTTON_8)) {
        return static_cast<Mousecode>(button - 1);
    }
    return Mousecode::UNKNOWN;
}

void SDLWindow::onEvent(const SDL_Event& event) {
    switch (event.type) {
        case SDL_EVENT_QUIT:
        case SDL_EVENT_WINDOW_CLOSE_REQUESTED:
            setShouldClose(true);
            setShouldRefresh();
            break;
        case SDL_EVENT_WINDOW_RESIZED:
        case SDL_EVENT_WINDOW_MAXIMIZED:
        case SDL_EVENT_WINDOW_RESTORED:
            updateSize();
            break;
        case SDL_EVENT_WINDOW_EXPOSED:
            setShouldRefresh();
            break;
        case SDL_EVENT_WINDOW_FOCUS_LOST:
            // keys are released by SDL itself
            input.releaseMouseButtons();
            break;
        case SDL_EVENT_KEY_DOWN:
        case SDL_EVENT_KEY_UP: {
            setShouldRefresh();
            auto key = sdl_keycodes::from_scancode(event.key.scancode);
            if (key != Keycode::UNKNOWN) {
                input.onKeyCallback(static_cast<int>(key), event.key.down);
            }
            break;
        }
        case SDL_EVENT_TEXT_INPUT: {
            const char* text = event.text.text;
            while (Uint32 codepoint = SDL_StepUTF8(&text, nullptr)) {
                input.codepoints.push_back(codepoint);
            }
            setShouldRefresh();
            break;
        }
        case SDL_EVENT_MOUSE_BUTTON_DOWN:
        case SDL_EVENT_MOUSE_BUTTON_UP: {
            setShouldRefresh();
            auto button = convert_mouse_button(event.button.button);
            if (button != Mousecode::UNKNOWN) {
                input.onMouseCallback(
                    static_cast<int>(button), event.button.down
                );
            }
            break;
        }
        case SDL_EVENT_MOUSE_MOTION:
            if (input.isCursorLocked()) {
                input.moveLockedCursor(event.motion.xrel, event.motion.yrel);
            } else {
                input.setCursorPosition(event.motion.x, event.motion.y);
            }
            setShouldRefresh();
            break;
        case SDL_EVENT_MOUSE_WHEEL:
            input.scroll += event.wheel.y;
            setShouldRefresh();
            break;
    }
}

void SDLInput::processEvents(bool waitForRefresh) {
    if (waitForRefresh) {
        // the event is left in the queue
        SDL_WaitEventTimeout(nullptr, 500);
    }
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        handler->onEvent(event);
    }
}

static void create_standard_cursors() {
    // same order as in CursorShape
    static constexpr SDL_SystemCursor shapes[] {
        SDL_SYSTEM_CURSOR_DEFAULT,
        SDL_SYSTEM_CURSOR_TEXT,
        SDL_SYSTEM_CURSOR_CROSSHAIR,
        SDL_SYSTEM_CURSOR_POINTER,
        SDL_SYSTEM_CURSOR_EW_RESIZE,
        SDL_SYSTEM_CURSOR_NS_RESIZE,
        SDL_SYSTEM_CURSOR_NWSE_RESIZE,
        SDL_SYSTEM_CURSOR_NESW_RESIZE,
        SDL_SYSTEM_CURSOR_MOVE,
        SDL_SYSTEM_CURSOR_NOT_ALLOWED,
    };
    static_assert(std::size(shapes) == std::size(standard_cursors));
    for (size_t i = 0; i < std::size(shapes); i++) {
        standard_cursors[i] = SDL_CreateSystemCursor(shapes[i]);
    }
}

static void setup_hints() {
    // signals are handled by the engine
    SDL_SetHint(SDL_HINT_NO_SIGNAL_HANDLERS, "1");
    // do not ignore the click that focuses the window
    SDL_SetHint(SDL_HINT_MOUSE_FOCUS_CLICKTHROUGH, "1");
    // use system mouse speed and acceleration when cursor is locked
    SDL_SetHint(SDL_HINT_MOUSE_RELATIVE_SYSTEM_SCALE, "1");
}

static void setup_gl_attributes(int samples) {
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
#ifdef __APPLE__
    SDL_GL_SetAttribute(
        SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE
    );
    SDL_GL_SetAttribute(
        SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_FORWARD_COMPATIBLE_FLAG
    );
#endif
    SDL_GL_SetAttribute(SDL_GL_RED_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_GREEN_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_BLUE_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_ALPHA_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, samples > 0 ? 1 : 0);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, samples);
}

static std::pair<SDL_Window*, SDL_GLContext> create_window(
    const std::string& title, int width, int height, int samples
) {
    setup_gl_attributes(samples);
    auto window = SDL_CreateWindow(
        title.c_str(), width, height, SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE
    );
    if (!check_sdl(window != nullptr, "create window")) {
        return {nullptr, nullptr};
    }
    auto context = SDL_GL_CreateContext(window);
    if (!check_sdl(context != nullptr, "create OpenGL context")) {
        SDL_DestroyWindow(window);
        return {nullptr, nullptr};
    }
    return {window, context};
}

std::tuple<
    std::unique_ptr<Window>, 
    std::unique_ptr<Input>
> Window::initialize(DisplaySettings* settings, std::string title) {
    int width = settings->width.get();
    int height = settings->height.get();
    const int samples = settings->samples.get();

    SDL_SetMainReady();
    setup_hints();
    if (!check_sdl(SDL_Init(SDL_INIT_VIDEO), "initialize SDL")) {
        return {nullptr, nullptr};
    }

    auto [window, context] = create_window(title, width, height, samples);
    if (window == nullptr && samples > 0) {
        logger.warning() << "retrying without multisampling";
        std::tie(window, context) = create_window(title, width, height, 0);
    }
    if (window == nullptr) {
        SDL_Quit();
        return {nullptr, nullptr};
    }
    // actual size may differ from the requested one
    SDL_GetWindowSize(window, &width, &height);

    if (!initialize_gl(width, height)) {
        SDL_GL_DestroyContext(context);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return {nullptr, nullptr};
    }

    SDL_GL_SetSwapInterval(1);
    // text input is used by the engine at any time
    check_sdl(SDL_StartTextInput(window), "start text input");
    input_util::initialize();
    create_standard_cursors();

    logger.info() << "display content scale: "
                  << SDL_GetDisplayContentScale(SDL_GetPrimaryDisplay());

    auto inputPtr = std::make_unique<SDLInput>(window);
    auto windowPtr = std::make_unique<SDLWindow>(
        *inputPtr, window, context, settings, width, height
    );
    inputPtr->setHandler(windowPtr.get());
    return {std::move(windowPtr), std::move(inputPtr)};
}

void display::clear() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void display::clearDepth() {
    glClear(GL_DEPTH_BUFFER_BIT);
}

void display::setBgColor(glm::vec3 color) {
    glClearColor(color.r, color.g, color.b, 1.0f);
}

void display::setBgColor(glm::vec4 color) {
    glClearColor(color.r, color.g, color.b, color.a);
}
