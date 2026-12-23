// {{NAME}} by {{VENDOR}} - loop a slice of Content/sample.wav and scrub it with MIDI knobs.
#include "mpc_plugin.h"
#include "dsp/wav.h"

#include <cmath>
#include <vector>

namespace { enum { kStart = 0, kLength, kPitch, kSmooth, kVolume, kLearn }; }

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
{{MPE_ENABLE}}    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        (void)maxBlockSize;
        sr_ = (float)sampleRate;
        data_.clear();
        dsp::WavData w;
        if (dsp::loadWav(mpc::contentPath("sample.wav"), w))
        {
            data_.assign(w.numFrames(), 0.0f);
            for (int c = 0; c < w.numChannels(); ++c)
                for (size_t i = 0; i < w.numFrames(); ++i)
                    data_[i] += w.channels[c][i] / (float)w.numChannels();
            fileRate_ = (float)w.sampleRate;
        }
        if (data_.size() < 2)
        {
            // No file found: a built-in sweep, so there is still something to scrub.
            fileRate_ = sr_;
            data_.resize((size_t)(sr_ * 2.0f));
            float ph = 0.0f;
            for (size_t i = 0; i < data_.size(); ++i)
            {
                ph += (80.0f + 1500.0f * (float)i / (float)data_.size()) / sr_;
                data_[i] = 0.5f * std::sin(6.2831853f * ph);
            }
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
        start_ = value_[kStart];
        len_ = value_[kLength];
    }

    void process(mpc::ProcessContext& ctx) override
    {
        if (data_.size() < 2) return;
        float* outL = ctx.outputs[0];
        float* outR = ctx.numOutputs > 1 ? ctx.outputs[1] : nullptr;

        // A knob on the Force takes over again as soon as you move it.
        for (int k = 0; k < 3; ++k)
        {
            const float v = get(k);
            if (v != last_[k]) { value_[k] = last_[k] = v; }
        }
        const bool learning = getBool(kLearn);
        if (learning && !wasLearning_) { learned_ = 0; cc_[0] = cc_[1] = cc_[2] = -1; }
        wasLearning_ = learning;

        const float smooth = get(kSmooth) * 0.01f;
        const float gain = std::pow(10.0f, get(kVolume) / 20.0f);
        const double n = (double)data_.size();
        int m = 0;

        for (int i = 0; i < ctx.numFrames; ++i)
        {
            while (m < ctx.numMidiEvents && ctx.midi[m].sampleOffset <= i)
                handleMidi(ctx.midi[m++], learning);

            start_ += 0.003f * (value_[kStart] - start_);
            len_   += 0.003f * (value_[kLength] - len_);
            const double length = len_ * 0.001 * fileRate_;
            const double begin = start_ * 0.01 * (n - 1.0);

            const float ratio = std::pow(2.0f, (value_[kPitch] + (float)(lastNote_ - 60)) / 12.0f);
            pos_ += ratio * fileRate_ / sr_;
            if (pos_ >= length) pos_ = std::fmod(pos_, length);

            float s = read(begin + pos_);
            // Crossfade the loop seam so it does not click.
            const double fade = length * 0.5 * smooth;
            if (fade > 1.0 && pos_ > length - fade)
            {
                const float t = (float)((pos_ - (length - fade)) / fade);
                s += t * (read(begin + pos_ - length) - s);
            }

            env_ += 0.005f * ((note_ >= 0 ? 1.0f : 0.0f) - env_);
            outL[i] = s * env_ * gain;
            if (outR) outR[i] = outL[i];
        }
    }

    void saveExtraState(std::vector<uint8_t>& out) override
    {
        out.clear();
        for (int k = 0; k < 3; ++k) out.push_back((uint8_t)(cc_[k] + 1));
    }

    void loadExtraState(const uint8_t* data, size_t size) override
    {
        if (size < 3) return;
        for (int k = 0; k < 3; ++k) cc_[k] = (int)data[k] - 1;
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

    float read(double p) const
    {
        const double n = (double)data_.size();
        p = std::fmod(p, n);
        if (p < 0.0) p += n;
        const size_t a = (size_t)p % data_.size();
        const size_t b = (a + 1) % data_.size();
        const float f = (float)(p - std::floor(p));
        return data_[a] + f * (data_[b] - data_[a]);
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
            if (learning && learned_ < 3 && number != cc_[0] && number != cc_[1])
                cc_[learned_++] = number;
            const float x = amount / 127.0f;
            if (number == cc_[kStart])  value_[kStart]  = 100.0f * x;
            if (number == cc_[kLength]) value_[kLength] = std::pow(2000.0f, x);
            if (number == cc_[kPitch])  value_[kPitch]  = -24.0f + 48.0f * x;
        }
    }

    std::vector<float> data_;
    double pos_ = 0.0;
    float sr_ = 44100.0f, fileRate_ = 44100.0f, env_ = 0.0f;
    float value_[3] = {}, last_[3] = {}, start_ = 0.0f, len_ = 3.82f;
    int cc_[3] = { -1, -1, -1 };
    int learned_ = 0, note_ = -1, lastNote_ = 60;
    bool wasLearning_ = false;
};

MPC_PLUGIN_ENTRY({{CLASS}})
