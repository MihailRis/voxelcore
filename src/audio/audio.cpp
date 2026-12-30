#include "audio.hpp"

#include <iostream>
#include <stdexcept>
#include <utility>

#include "io/io.hpp"
#include "coders/ogg.hpp"
#include "coders/wav.hpp"
#include "AL/ALAudio.hpp"
#include "NoAudio.hpp"
#include "debug/Logger.hpp"
#include "debug/EventBus.hpp"
#include "util/ObjectsKeeper.hpp"

static debug::Logger logger("audio");

using namespace audio;

namespace {
    speakerid_t nextId = 1;
    Backend* backend;
    std::unordered_map<speakerid_t, std::unique_ptr<Speaker>> speakers;
    std::unordered_map<speakerid_t, std::shared_ptr<Stream>> streams;
    std::vector<std::unique_ptr<Channel>> channels;
    util::ObjectsKeeper objects_keeper {};
    std::unique_ptr<InputDevice> input_device = nullptr;
    static bool input_enabled = false;
}

Channel::Channel(std::string name, bool effects)
    : name(std::move(name)), effects(effects) {
}

float Channel::getVolume() const {
    return volume;
}

void Channel::setVolume(float volume) {
    this->volume = std::max(0.0f, std::min(volume, 1.0f));
}

const std::string& Channel::getName() const {
    return name;
}

// see pause logic in audio::update
void Channel::pause() {
    paused = true;
}

// see pause logic in audio::update
void Channel::resume() {
    paused = false;
}

bool Channel::isPaused() const {
    return paused;
}

bool Channel::isEffectsApplied() const {
    return effects;
}

size_t PCMStream::readFully(char* buffer, size_t bufferSize, bool loop) {
    if (!isOpen()) {
        return 0;
    }
    size_t size = 0;
    do {
        size_t bytes = 0;
        do {
            bytes = read(buffer, bufferSize);
            if (bytes == PCMStream::ERROR) {
                return size;
            }
            size += bytes;
            bufferSize -= bytes;
            buffer += bytes;
        } while (bytes > 0 && bufferSize > 0);

        if (bufferSize == 0) {
            break;
        }

        if (loop) {
            seek(0);
        }
    } while (loop);
    return size;
}

/// @brief pcm source that does not initialize buffer
class PCMVoidSource : public PCMStream {
    size_t totalSamples;
    size_t remain;
    uint sampleRate;
    bool seekable;
    bool closed = false;
public:
    PCMVoidSource(size_t totalSamples, uint sampleRate, bool seekable)
        : totalSamples(totalSamples),
          remain(totalSamples),
          sampleRate(sampleRate),
          seekable(seekable) {
    }

    size_t read(char*, size_t bufferSize) override {
        if (closed) {
            return 0;
        }
        if (!seekable) {
            return bufferSize;
        }
        size_t n = std::min(bufferSize, totalSamples);
        remain -= n;
        return n;
    }

    void close() override {
        closed = true;
    }

    bool isOpen() const override {
        return !closed;
    }

    size_t getTotalSamples() const override {
        return totalSamples;
    }

    duration_t getTotalDuration() const override {
        return static_cast<duration_t>(totalSamples) /
               static_cast<duration_t>(sampleRate);
    }

    uint getChannels() const override {
        return 1;
    }

    uint getSampleRate() const override {
        return sampleRate;
    }

    uint getBitsPerSample() const override {
        return 8;
    }

    bool isSeekable() const override {
        return seekable;
    }

    void seek(size_t position) override {
        if (closed || !seekable) {
            return;
        }
        position %= totalSamples;
        remain = totalSamples - position;
    }
};

void audio::initialize(
    bool enabled, bool inputEnabled, AudioSettings& settings
) {
    enabled = enabled && settings.enabled.get();
    if (enabled) {
        logger.info() << "initializing ALAudio backend";
        backend = ALAudio::create(settings).release();
    }
    if (backend == nullptr) {
        if (enabled) {
            std::cerr << "could not to initialize audio" << std::endl;
        }
        logger.info() << "initializing NoAudio backend";
        backend = NoAudio::create().release();
    }
    if (settings.inputDevice.get() == "auto") {
        auto inputDevices = audio::get_input_devices_names();
        if (!inputDevices.empty()) {
            settings.inputDevice.set(inputDevices.at(0));
        }
    }
    struct {
        std::string name;
        NumberSetting* setting;
        bool effects;
    } builtin_channels[] {
        {"master", &settings.volumeMaster, false},
        {"regular", &settings.volumeRegular, true},
        {"music", &settings.volumeMusic, false},
        {"ambient", &settings.volumeAmbient, true},
        {"ui", &settings.volumeUI, false}
    };
    for (auto& channel : builtin_channels) {
        create_channel(channel.name, channel.effects);
        objects_keeper.keepAlive(channel.setting->observe([=](auto value) {
            audio::get_channel(channel.name)->setVolume(value * value);
        }, true));
    }
    objects_keeper.keepAlive(settings.acousticEffects.observe([=](bool value) {
        if (value) return;
        backend->setAcoustics(audio::Acoustics {});
    }, true));

    ::input_enabled = inputEnabled;

    objects_keeper.keepAlive(settings.recordingEnabled.observe([&settings](bool enabled) {
        if (!::input_enabled) {
            return;
        }
        if (!enabled && ::input_device == nullptr) {
            return;
        }
        if (enabled) {
            const auto& targetDevice = settings.inputDevice.get();
            logger.info() << "recording enabled; target input device is "
                          << (targetDevice.empty() ? "not specified"
                                                   : targetDevice);
            ::input_device = backend->openInputDevice(
                settings.inputDevice.get(), 44100, 1, 16
            );
            if (::input_device != nullptr) {
                logger.error() << "could not create input device";
                ::input_device->startCapture();
            }
        } else {
            if (::input_device) {
                ::input_device->stopCapture();
            }
            ::input_device = nullptr;
        }
    }, true));
}

InputDevice* audio::get_input_device() {
    return input_device.get();
}

std::unique_ptr<PCM> audio::load_PCM(const io::path& file, bool headerOnly) {
    if (!io::exists(file)) {
        throw std::runtime_error("file not found '" + file.string() + "'");
    }
    std::string ext = file.extension();
    if (ext == ".wav" || ext == ".WAV") {
        return wav::load_pcm(file, headerOnly);
    } else if (ext == ".ogg" || ext == ".OGG") {
        return ogg::load_pcm(file, headerOnly);
    }
    throw std::runtime_error("unsupported audio format");
}

std::unique_ptr<Sound> audio::load_sound(const io::path& file, bool keepPCM) {
    std::shared_ptr<PCM> pcm(
        load_PCM(file, !keepPCM && backend->isDummy()).release()
    );
    return create_sound(pcm, keepPCM);
}

std::unique_ptr<Sound> audio::create_sound(
    std::shared_ptr<PCM> pcm, bool keepPCM
) {
    return backend->createSound(std::move(pcm), keepPCM);
}

std::unique_ptr<PCMStream> audio::open_PCM_stream(const io::path& file) {
    if (!io::exists(file)) {
        io::path candidate = file.string() + ".wav";
        if (io::exists(candidate)) {
            return wav::create_stream(candidate);
        }
        candidate = file.string() + ".ogg";
        if (io::exists(candidate)) {
            return ogg::create_stream(candidate);
        }
        throw std::runtime_error("file not found '" + file.string() + "'");
    }

    std::string ext = file.extension();
    if (ext == ".wav" || ext == ".WAV") {
        return wav::create_stream(file);
    } else if (ext == ".ogg" || ext == ".OGG") {
        return ogg::create_stream(file);
    }
    throw std::runtime_error("unsupported audio stream format");
}

std::unique_ptr<Stream> audio::open_stream(
    const io::path& file, bool keepSource
) {
    if (!keepSource && backend->isDummy()) {
        auto header = load_PCM(file, true);
        // using void source sized as audio instead of actual audio file
        return open_stream(
            std::make_shared<PCMVoidSource>(
                header->totalSamples, header->sampleRate, header->seekable
            ),
            keepSource
        );
    }
    return open_stream(
        std::shared_ptr<PCMStream>(open_PCM_stream(file)), keepSource
    );
}

std::unique_ptr<Stream> audio::open_stream(
    std::shared_ptr<PCMStream> stream, bool keepSource
) {
    return backend->openStream(std::move(stream), keepSource);
}

std::unique_ptr<InputDevice> audio::open_input_device(
    const std::string& deviceName, uint sampleRate, uint channels, uint bitsPerSample
) {
    return backend->openInputDevice(
        deviceName, sampleRate, channels, bitsPerSample
    );
}

std::vector<std::string> audio::get_input_devices_names() {
    return backend->getInputDeviceNames();
}

std::vector<std::string> audio::get_output_devices_names() {
    return backend->getOutputDeviceNames();
}

void audio::set_input_device(const std::string& deviceName) {
    logger.info() << "setting input device to " << deviceName;
    if (!::input_enabled) {
        logger.warning() << "unable to set input device due to project permissions";
        return;
    }
    if (deviceName == audio::DEVICE_NONE) {
        if (::input_device) {
            ::input_device->stopCapture();
        }
        ::input_device = nullptr;
        return;
    }
    auto newDevice = backend->openInputDevice(deviceName, 44100, 1, 16);
    if (newDevice == nullptr) {
        logger.error() << "could not open input device: " << deviceName;
        return;
    }

    if (::input_device) {
        ::input_device->stopCapture();
    }
    ::input_device = std::move(newDevice);
    if (::input_device) {
        ::input_device->startCapture();
    }
}

void audio::set_listener(
    glm::vec3 position, glm::vec3 velocity, glm::vec3 lookAt, glm::vec3 up
) {
    backend->setListener(position, velocity, lookAt, up);
}

using AudioAction = debug::AudioEvent::Action;

static void trace_speaker(AudioAction action, speakerid_t id, const Speaker& speaker) {
    auto& bus = debug::EventBus::instance();
    if (!bus.isEnabled()) return;
    // A manually stopped OpenAL source has already been released.
    auto pos = speaker.isManuallyStopped() ? glm::vec3(0) : speaker.getPosition();
    bus.push(debug::AudioEvent {
        action, id, speaker.getChannel(), pos.x, pos.y, pos.z, speaker.getVolume()
    });
}

void remove_lower_priority_speaker(int priority) {
    for (auto it = speakers.begin(); it != speakers.end();) {
        if (it->second->getPriority() < priority && it->second->isPaused()) {
            trace_speaker(AudioAction::PREEMPTED, it->first, *it->second);
            it->second->stop();
            streams.erase(it->first);
            speakers.erase(it);
            return;
        }
        it++;
    }
    for (auto it = speakers.begin(); it != speakers.end();) {
        if (it->second->getPriority() < priority) {
            trace_speaker(AudioAction::PREEMPTED, it->first, *it->second);
            it->second->stop();
            streams.erase(it->first);
            speakers.erase(it);
            return;
        }
        it++;
    }
}

speakerid_t audio::play(
    Sound* sound,
    glm::vec3 position,
    bool relative,
    float volume,
    float pitch,
    bool loop,
    int priority,
    int channel
) {
    if (sound == nullptr) {
        return 0;
    }
    if (!sound->variants.empty()) {
        size_t index = rand() % (sound->variants.size() + 1);
        if (index < sound->variants.size()) {
            sound = sound->variants[index].get();
        }
    }
    auto speaker_ptr = sound->newInstance(priority, channel);
    if (speaker_ptr == nullptr) {
        remove_lower_priority_speaker(priority);
        speaker_ptr = sound->newInstance(priority, channel);
    }
    if (speaker_ptr == nullptr) {
        return 0;
    }
    auto speaker = speaker_ptr.get();
    speakerid_t id = nextId++;
    speakers.try_emplace(id, std::move(speaker_ptr));
    speaker->setPosition(position);
    speaker->setVolume(volume);
    speaker->setPitch(pitch);
    speaker->setLoop(loop);
    speaker->setRelative(relative);
    speaker->play();
    trace_speaker(AudioAction::PLAY, id, *speaker);
    return id;
}

speakerid_t audio::play(
    const std::shared_ptr<Stream>& stream,
    glm::vec3 position,
    bool relative,
    float volume,
    float pitch,
    bool loop,
    int channel
) {
    auto speaker_ptr = stream->createSpeaker(loop, channel);
    if (speaker_ptr == nullptr) {
        remove_lower_priority_speaker(PRIORITY_HIGH);
        speaker_ptr = stream->createSpeaker(loop, channel);
    }
    if (speaker_ptr == nullptr) {
        return 0;
    }
    auto speaker = speaker_ptr.get();
    speakerid_t id = nextId++;
    streams.try_emplace(id, stream);
    speakers.try_emplace(id, std::move(speaker_ptr));
    stream->bindSpeaker(id);

    speaker->setPosition(position);
    speaker->setVolume(volume);
    speaker->setPitch(pitch);
    speaker->setLoop(false);
    speaker->setRelative(relative);
    speaker->play();
    trace_speaker(AudioAction::PLAY, id, *speaker);
    return id;
}

speakerid_t audio::play_stream(
    const io::path& file,
    glm::vec3 position,
    bool relative,
    float volume,
    float pitch,
    bool loop,
    int channel
) {
    std::shared_ptr<Stream> stream(open_stream(file, false));
    stream->setStopOnEnd(true);
    return play(stream, position, relative, volume, pitch, loop, channel);
}

Speaker* audio::get_speaker(speakerid_t id) {
    auto found = speakers.find(id);
    if (found == speakers.end()) {
        return nullptr;
    }
    return found->second.get();
}

int audio::create_channel(const std::string& name, bool effects) {
    int index = get_channel_index(name);
    if (index != -1) {
        return index;
    }
    channels.emplace_back(std::make_unique<Channel>(name, effects));
    return channels.size() - 1;
}

int audio::get_channel_index(const std::string& name) {
    int index = 0;
    for (auto& channel : channels) {
        if (channel->getName() == name) {
            return index;
        }
        index++;
    }
    return -1;
}

Channel* audio::get_channel(int index) {
    if (index < 0 || index >= int(channels.size())) {
        return nullptr;
    }
    return channels.at(index).get();
}

Channel* audio::get_channel(const std::string& name) {
    return get_channel(get_channel_index(name));
}

std::shared_ptr<Stream> audio::get_associated_stream(speakerid_t id) {
    auto found = streams.find(id);
    if (found != streams.end()) {
        return found->second;
    }
    return nullptr;
}

size_t audio::count_speakers() {
    return speakers.size();
}

size_t audio::count_streams() {
    return streams.size();
}

void audio::update(double delta) {
    backend->update(delta);

    for (auto& entry : streams) {
        entry.second->update(delta);
    }

    for (auto it = speakers.begin(); it != speakers.end();) {
        auto speaker = it->second.get();
        int speakerChannel = speaker->getChannel();
        auto channel = get_channel(speakerChannel);
        if (channel != nullptr) {
            speaker->update(channel);
        }
        if (speaker->isStopped()) {
            auto foundStream = streams.find(it->first);
            if (foundStream == streams.end() ||
                speaker->isManuallyStopped() ||
                foundStream->second->isStopOnEnd()) {
                trace_speaker(
                    speaker->isManuallyStopped() ? AudioAction::STOPPED : AudioAction::FINISHED,
                    it->first, *speaker
                );
                streams.erase(it->first);
                it = speakers.erase(it);
            } else {
                it++;
            }
        } else {
            it++;
        }
    }
}

void audio::set_acoustics(Acoustics acoustics) {
    backend->setAcoustics(std::move(acoustics));
}

void audio::reset_channel(int index) {
    auto channel = get_channel(index);
    if (channel == nullptr) {
        return;
    }
    for (auto& entry : speakers) {
        if (entry.second->getChannel() == index) {
            trace_speaker(AudioAction::RESET, entry.first, *entry.second);
            entry.second->stop();
        }
    }
    for (auto& entry : streams) {
        entry.second->update(0.0f);
    }
    for (auto it = speakers.begin(); it != speakers.end();) {
        auto speaker = it->second.get();
        int speakerChannel = speaker->getChannel();
        if (speakerChannel == index) {
            streams.erase(it->first);
            it = speakers.erase(it);
        } else {
            it++;
        }
    }
    if (channel->isPaused()) {
        channel->resume();
    }
}

void audio::close() {
    if (input_device) {
        input_device->stopCapture();
    }
    for (const auto& entry : speakers) {
        trace_speaker(AudioAction::SHUTDOWN, entry.first, *entry.second);
    }
    speakers.clear();
    delete backend;
    backend = nullptr;
    objects_keeper.clearKeepedObjects();
}
