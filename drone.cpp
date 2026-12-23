// {{NAME}} by {{VENDOR}} - a self-evolving drone. Hold a note to play it.
#include "mpc_plugin.h"

#include <cmath>
#include <vector>
#include <algorithm>

namespace {
enum { kOsc = 0, kFilter, kDelay, kFlow, kVolume };
constexpr float kTwoPi = 6.28318530718f;
}

class {{CLASS}} : public mpc::Plugin
{
public:
    {{CLASS}}() : mpc::Plugin(makeInfo())
    {
        addParam(mpc::floatParam("osc",    "Osc",    0.0f, 100.0f, 35.0f, "%", 0));
        addParam(mpc::floatParam("filter", "Filter", 0.0f, 100.0f, 60.0f, "%", 0));
        addParam(mpc::floatParam("delay",  "Delay",  0.0f, 100.0f, 40.0f, "%", 0));
        addParam(mpc::floatParam("flow",   "Flow",   0.0f, 100.0f, 30.0f, "%", 0));
        addParam(mpc::floatParam("volume", "Volume", -40.0f, 0.0f, -12.0f, "dB", 1));
{{MPE_ENABLE}}    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        (void)maxBlockSize;
        sr_ = (float)sampleRate;
        size_ = (int)(sr_ * 1.5f);
        bufL_.assign(size_, 0.0f);
        bufR_.assign(size_, 0.0f);
        reset();
    }

    void reset() override
    {
        std::fill(bufL_.begin(), bufL_.end(), 0.0f);
        std::fill(bufR_.begin(), bufR_.end(), 0.0f);
        for (int i = 0; i < 4; ++i) { phase_[i] = 0.0f; out_[i] = 0.0f; lfo_[i] = 0.25f * i; }
        ic1_ = ic2_ = dcIn_ = dcOut_ = 0.0f;
        write_ = 0;
        note_ = -1;
        env_ = 0.0f;
        osc_ = get(kOsc) * 0.01f;
        cut_ = get(kFilter) * 0.01f;
        del_ = get(kDelay) * 0.01f;
        flow_ = get(kFlow) * 0.01f;
        gain_ = std::pow(10.0f, get(kVolume) / 20.0f);
    }

    void process(mpc::ProcessContext& ctx) override
    {
        if (size_ == 0) return;
        float* outL = ctx.outputs[0];
        float* outR = ctx.numOutputs > 1 ? ctx.outputs[1] : nullptr;
        const float tOsc = get(kOsc) * 0.01f, tCut = get(kFilter) * 0.01f;
        const float tDel = get(kDelay) * 0.01f, tFlow = get(kFlow) * 0.01f;
        const float tGain = std::pow(10.0f, get(kVolume) / 20.0f);
        const float ratio[4] = { 1.0f, 1.503f, 0.498f, 2.997f };
        const float rate[4]  = { 0.031f, 0.047f, 0.071f, 0.113f };
        int m = 0;

        for (int i = 0; i < ctx.numFrames; ++i)
        {
            while (m < ctx.numMidiEvents && ctx.midi[m].sampleOffset <= i)
                handleMidi(ctx.midi[m++]);

            osc_  += 0.001f * (tOsc - osc_);
            cut_  += 0.001f * (tCut - cut_);
            del_  += 0.0001f * (tDel - del_);
            flow_ += 0.001f * (tFlow - flow_);
            gain_ += 0.002f * (tGain - gain_);
            env_  += (note_ >= 0 ? 0.0002f : 0.00005f) * ((note_ >= 0 ? 1.0f : 0.0f) - env_);

            float wander[4];
            for (int k = 0; k < 4; ++k)
            {
                lfo_[k] += rate[k] * (0.2f + 6.0f * flow_) / sr_;
                if (lfo_[k] >= 1.0f) lfo_[k] -= 1.0f;
                wander[k] = std::sin(kTwoPi * lfo_[k]) * flow_;
            }

            // Four oscillators in a ring, each bending the next one's phase.
            for (int k = 0; k < 4; ++k)
            {
                phase_[k] += freq_ * ratio[k] * (1.0f + 0.03f * wander[k]) / sr_;
                phase_[k] -= std::floor(phase_[k]);
                const float depth = osc_ * (0.6f + 0.5f * wander[(k + 1) % 4]);
                out_[k] = std::sin(kTwoPi * (phase_[k] + depth * out_[(k + 3) % 4]));
            }
            const float raw = 0.25f * (out_[0] + out_[1] + out_[2] + out_[3]);

            // Resonant low-pass filter.
            const float hz = mpc::clamp(60.0f * std::pow(150.0f, cut_) * (1.0f + 0.5f * wander[2]), 30.0f, 0.4f * sr_);
            const float g = std::tan(3.14159265f * hz / sr_);
            const float a1 = 1.0f / (1.0f + g * (g + 0.5f));
            const float v1 = a1 * (ic1_ + g * (raw - ic2_));
            const float v2 = ic2_ + g * v1;
            ic1_ = 2.0f * v1 - ic1_;
            ic2_ = 2.0f * v2 - ic2_;
            const float dry = v2 * env_;

            // Cross-feeding stereo delay, soft clipped so it cannot run away.
            const float dL = readDelay(bufL_, 0.37f + 0.08f * wander[0]);
            const float dR = readDelay(bufR_, 0.53f + 0.11f * wander[3]);
            const float fb = 0.85f * del_;
            bufL_[write_] = std::tanh(dry + fb * dR);
            bufR_[write_] = std::tanh(fb * dL);
            write_ = (write_ + 1) % size_;

            const float left = dry + del_ * dL;
            const float right = dry + del_ * dR;
            outL[i] = std::tanh(left) * gain_;
            if (outR) outR[i] = std::tanh(right) * gain_;
        }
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

    float readDelay(const std::vector<float>& buf, float seconds) const
    {
        float pos = (float)write_ - seconds * sr_;
        while (pos < 0.0f) pos += (float)size_;
        const int a = (int)pos % size_;
        const int b = (a + 1) % size_;
        const float frac = pos - std::floor(pos);
        return buf[a] + frac * (buf[b] - buf[a]);
    }

    void handleMidi(const mpc::MidiEvent& e)
    {
        if (e.isNoteOn())
        {
            note_ = e.note();
            freq_ = mpc::noteToHz((float)note_);
        }
        else if (e.isAllNotesOff() || (e.isNoteOff() && e.note() == note_))
        {
            note_ = -1;
        }
    }

    std::vector<float> bufL_, bufR_;
    float phase_[4] = {}, out_[4] = {}, lfo_[4] = {};
    float ic1_ = 0.0f, ic2_ = 0.0f, dcIn_ = 0.0f, dcOut_ = 0.0f;
    float osc_ = 0.0f, cut_ = 0.5f, del_ = 0.0f, flow_ = 0.0f, gain_ = 0.25f;
    float env_ = 0.0f, freq_ = 110.0f, sr_ = 44100.0f;
    int   write_ = 0, size_ = 0, note_ = -1;
};

MPC_PLUGIN_ENTRY({{CLASS}})
