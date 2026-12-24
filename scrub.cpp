// {{NAME}} by {{VENDOR}} - loop slices of the WAVs in "Scrub Samples" and scrub it with MIDI knobs.
#include "mpc_plugin.h"
#include "dsp/wav.h"

#include <cmath>
#include <vector>
#include <string>
#include <algorithm>
#include <dirent.h>

namespace { enum { kStart = 0, kLength, kPitch, kSmooth, kVolume, kLearn, kSample }; }

class {{CLASS}} : public mpc::Plugin
{
public:
    {{CLASS}}() : mpc::Plugin(makeInfo())
    {
        addParam(mpc::floatParam("start",  "Start",  0.0f, 100.0f, 0.0f, "%", 1));
        // 3.82 ms is one cycle of middle C.
        addParam(mpc::logParam  ("length", "Length", 1.0f, 2000.0f, 3.82f, "ms", 2));
        addParam(mpc::floatParam("pitch",  "Pitch",  -24.0f, 24.0f, 0.0f, "st", 1));
        addParam(mpc::floatParam("smooth", "Smooth", 0.0f, 100.0f, 25.0f, "%", 0));
        addParam(mpc::floatParam("volume", "Volume", -40.0f, 0.0f, -12.0f, "dB", 1));
        addParam(mpc::boolParam ("learn",  "Learn",  false));
        addParam(mpc::intParam  ("sample", "Sample", 1, 20, 1, ""));
{{MPE_ENABLE}}    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        (void)maxBlockSize;
        sr_ = (float)sampleRate;
        bank_.clear();
        // "Scrub Samples" sits next to "VST2 Plugins" on the same drive.
        const std::string drive = mpc::detail::parentOf(mpc::detail::parentOf(mpc::pluginFolder()));
        loadFolder(drive + "/Scrub Samples");
        if (bank_.empty()) loadFolder(mpc::contentFolder());
        if (bank_.empty())
        {
            // No files found: a built-in sweep, so there is still something to scrub.
            Clip c;
            c.rate = sr_;
            c.data.resize((size_t)(sr_ * 2.0f));
            float ph = 0.0f;
            for (size_t i = 0; i < c.data.size(); ++i)
            {
                ph += (80.0f + 1500.0f * (float)i / (float)c.data.size()) / sr_;
                c.data[i] = 0.5f * std::sin(6.2831853f * ph);
            }
            bank_.push_back(c);
        }
        reset();
    }

    void reset() override
    {
        pos_ = 0.0;
        env_ = 0.0f;
        note_ = -1;
        learned_ = 0;
        wasLearning_ = false;
        for (int k = 0; k < 3; ++k) { value_[k] = last_[k] = get(k); }
        pick_ = lastPick_ = getInt(kSample);
        current_ = -1;
        start_ = value_[kStart];
        len_ = value_[kLength];
    }

    void process(mpc::ProcessContext& ctx) override
    {
        if (bank_.empty()) return;
        float* outL = ctx.outputs[0];
        float* outR = ctx.numOutputs > 1 ? ctx.outputs[1] : nullptr;

        // A knob on the Force takes over again as soon as you move it.
        for (int k = 0; k < 3; ++k)
        {
            const float v = get(k);
            if (v != last_[k]) { value_[k] = last_[k] = v; }
        }
        const int knob = getInt(kSample);
        if (knob != lastPick_) pick_ = lastPick_ = knob;
        const bool learning = getBool(kLearn);
        if (learning && !wasLearning_) { learned_ = 0; cc_[0] = cc_[1] = cc_[2] = cc_[3] = -1; }
        wasLearning_ = learning;

        const float smooth = get(kSmooth) * 0.01f;
        const float gain = std::pow(10.0f, get(kVolume) / 20.0f);
        int m = 0;

        for (int i = 0; i < ctx.numFrames; ++i)
        {
            while (m < ctx.numMidiEvents && ctx.midi[m].sampleOffset <= i)
                handleMidi(ctx.midi[m++], learning);

            const int wanted = mpc::clamp(pick_, 1, (int)bank_.size()) - 1;
            if (wanted != current_) { current_ = wanted; pos_ = 0.0; env_ = 0.0f; }
            const Clip& clip = bank_[current_];
            const double n = (double)clip.data.size();
            const float fileRate = clip.rate;

            start_ += 0.003f * (value_[kStart] - start_);
            len_   += 0.003f * (value_[kLength] - len_);
            const double length = len_ * 0.001 * fileRate;
            const double begin = start_ * 0.01 * (n - 1.0);

            const float ratio = std::pow(2.0f, (value_[kPitch] + (float)(lastNote_ - 60)) / 12.0f);
            pos_ += ratio * fileRate / sr_;
            if (pos_ >= length) pos_ = std::fmod(pos_, length);

            float s = read(clip, begin + pos_);
            // Crossfade the loop seam so it does not click.
            const double fade = length * 0.5 * smooth;
            if (fade > 1.0 && pos_ > length - fade)
            {
                const float t = (float)((pos_ - (length - fade)) / fade);
                s += t * (read(clip, begin + pos_ - length) - s);
            }

            env_ += 0.005f * ((note_ >= 0 ? 1.0f : 0.0f) - env_);
            outL[i] = s * env_ * gain;
            if (outR) outR[i] = outL[i];
        }
    }

    void saveExtraState(std::vector<uint8_t>& out) override
    {
        out.clear();
        for (int k = 0; k < 4; ++k) out.push_back((uint8_t)(cc_[k] + 1));
    }

    void loadExtraState(const uint8_t* data, size_t size) override
    {
        for (size_t k = 0; k < 4 && k < size; ++k) cc_[k] = (int)data[k] - 1;
    }

private:
    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo info;
        info.name         = "{{NAME}}";
        info.vendor       = "{{VENDOR}}";
        info.uniqueId     = MPC_FOURCC(kUid[0], kUid[1], kUid[2], kUid[3]);
        info.version      = 1000;
        info.isInstrument = true;
        info.numInputs    = {{NUM_INPUTS}};
        info.numOutputs   = {{NUM_OUTPUTS}};
        info.tailSamples  = 0;
        return info;
    }

    static constexpr char kUid[5] = "{{UID}}";

    struct Clip { std::vector<float> data; float rate = 44100.0f; };

    // Loads up to 20 WAVs in name order, 30 seconds of each at most.
    void loadFolder(const std::string& folder)
    {
        std::vector<std::string> names;
        if (DIR* d = opendir(folder.c_str()))
        {
            while (dirent* e = readdir(d))
            {
                const std::string f = e->d_name;
                if (f.size() < 5 || f[0] == '.') continue;
                std::string end = f.substr(f.size() - 4);
                for (char& ch : end) if (ch >= 'A' && ch <= 'Z') ch += 32;
                if (end == ".wav") names.push_back(f);
            }
            closedir(d);
        }
        std::sort(names.begin(), names.end());
        for (const std::string& f : names)
        {
            if (bank_.size() >= 20) break;
            dsp::WavData w;
            if (!dsp::loadWav(folder + "/" + f, w) || w.numFrames() < 2) continue;
            Clip c;
            c.rate = (float)w.sampleRate;
            c.data.assign(std::min(w.numFrames(), (size_t)(w.sampleRate * 30.0)), 0.0f);
            for (int ch = 0; ch < w.numChannels(); ++ch)
                for (size_t i = 0; i < c.data.size(); ++i)
                    c.data[i] += w.channels[ch][i] / (float)w.numChannels();
            bank_.push_back(c);
        }
    }

    static float read(const Clip& c, double p)
    {
        const double n = (double)c.data.size();
        p = std::fmod(p, n);
        if (p < 0.0) p += n;
        const size_t a = (size_t)p % c.data.size();
        const size_t b = (a + 1) % c.data.size();
        const float f = (float)(p - std::floor(p));
        return c.data[a] + f * (c.data[b] - c.data[a]);
    }

    void handleMidi(const mpc::MidiEvent& e, bool learning)
    {
        if (e.isNoteOn())
        {
            if (note_ < 0) pos_ = 0.0;
            note_ = lastNote_ = e.note();
        }
        else if (e.isAllNotesOff() || (e.isNoteOff() && e.note() == note_))
        {
            note_ = -1;
        }
        else if (e.isController())
        {
            const int number = e.note();       // first data byte: knob number
            const int amount = e.velocity();   // second data byte: knob position
            if (learning && learned_ < 4 && number != cc_[0] && number != cc_[1] && number != cc_[2])
                cc_[learned_++] = number;
            const float x = amount / 127.0f;
            if (number == cc_[3])       pick_ = 1 + (int)(x * ((int)bank_.size() - 1) + 0.5f);
            if (number == cc_[kStart])  value_[kStart]  = 100.0f * x;
            if (number == cc_[kLength]) value_[kLength] = std::pow(2000.0f, x);
            if (number == cc_[kPitch])  value_[kPitch]  = -24.0f + 48.0f * x;
        }
    }

    std::vector<Clip> bank_;
    int current_ = -1, pick_ = 1, lastPick_ = 1;
    double pos_ = 0.0;
    float sr_ = 44100.0f, env_ = 0.0f;
    float value_[3] = {}, last_[3] = {}, start_ = 0.0f, len_ = 3.82f;
    int cc_[4] = { -1, -1, -1, -1 };
    int learned_ = 0, note_ = -1, lastNote_ = 60;
    bool wasLearning_ = false;
};

MPC_PLUGIN_ENTRY({{CLASS}})
