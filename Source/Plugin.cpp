#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_dsp/juce_dsp.h>
#include "DSP.h"
using APVTS = juce::AudioProcessorValueTreeState;
static const float hfList[] = {1600,1800,2100,2500,3400,4800,7100,18000};

struct Knob { const char* id; const char* name; float lo, hi, def; const char* unit; int x, y, size; };
static const Knob knobs[] = {
 {"lowBoost","LOW BOOST",0,12,0,"dB",22,125,90}, {"boostFreq","BOOST FREQ",60,400,120,"Hz",128,125,90},
 {"lowAtt","LOW ATTENUATION",-12,0,0,"dB",234,125,90}, {"attFreq","ATT. FREQ",100,1000,350,"Hz",340,125,90},
 {"highGain","HIGH GAIN",0,12,0,"dB",22,265,90}, {"highFreq","HIGH FREQ",2000,12000,7000,"Hz",128,265,90},
 {"drive","HARMONIC DRIVE",0,100,0,"%",234,265,90}, {"output","OUTPUT",-12,12,0,"dB",340,265,90},
 {"hfFreq","HF FREQUENCY",0,7,5,"",466,160,110}, {"hfGain","HF GAIN",-6,12,0,"dB",586,150,120},
 {"master","MASTER OUTPUT",-12,12,0,"dB",430,385,75} };

static APVTS::ParameterLayout layout() {
    APVTS::ParameterLayout l;
    for (auto& k : knobs) {
        juce::String id(k.id);
        if (id == "hfFreq") l.add(std::make_unique<juce::AudioParameterChoice>(juce::ParameterID{k.id,1}, k.name,
            juce::StringArray{"1.6 kHz","1.8 kHz","2.1 kHz","2.5 kHz","3.4 kHz","4.8 kHz","7.1 kHz","18 kHz"}, 5));
        else {
            juce::NormalisableRange<float> r(k.lo, k.hi, 0.1f);
            if (juce::String(k.unit) == "Hz") r.setSkewForCentre(std::sqrt(k.lo*k.hi));
            l.add(std::make_unique<juce::AudioParameterFloat>(juce::ParameterID{k.id,1}, k.name, r, k.def,
                  juce::AudioParameterFloatAttributes().withLabel(k.unit)));
        }
    }
    for (auto* b : {"power","bypass","protect"})
        l.add(std::make_unique<juce::AudioParameterBool>(juce::ParameterID{b,1}, b, juce::String(b) != "bypass"));
    return l;
}

class Proc : public juce::AudioProcessor {
public:
    APVTS state { *this, nullptr, "STATE", layout() };
    std::atomic<float> inPeak {0}, outPeak {0};
    Proc() : AudioProcessor(BusesProperties().withInput("In", juce::AudioChannelSet::stereo()).withOutput("Out", juce::AudioChannelSet::stereo())) {}
    float v(const char* id) const { return state.getRawParameterValue(id)->load(); }
    bool isBusesLayoutSupported(const BusesLayout& b) const override {
        auto o = b.getMainOutputChannelSet();
        return o == b.getMainInputChannelSet() && (o == juce::AudioChannelSet::mono() || o == juce::AudioChannelSet::stereo());
    }
    void prepareToPlay(double sr, int block) override {
        const int n = getTotalNumOutputChannels(), stages = sr < 80000 ? 1 : 0;
        maxBlock = juce::jmax(1, block);
        os = std::make_unique<juce::dsp::Oversampling<float>>((size_t) n, (size_t) stages,
             juce::dsp::Oversampling<float>::filterHalfBandPolyphaseIIR, true, true);
        os->initProcessing((size_t) maxBlock);
        rate = sr * (stages ? 2 : 1);
        for (auto& c : ch) c.prepare(rate);
        const int lat = juce::roundToInt(os->getLatencyInSamples());
        setLatencySamples(lat);
        dryLine.prepare({sr, (juce::uint32) maxBlock, (juce::uint32) n});
        dryLine.setMaximumDelayInSamples(lat + 1); dryLine.setDelay((float) lat);
        dry.setSize(n, maxBlock);
        for (int i = 0; i < 12; ++i) { sm[i].reset(rate, 0.03); sm[i].setCurrentAndTargetValue(target(i)); }
        wet.reset(sr, 0.02); wet.setCurrentAndTargetValue(active() ? 1.0f : 0.0f);
    }
    void releaseResources() override {}
    bool active() const { return v("power") > 0.5f && v("bypass") < 0.5f; }
    float target(int i) const {
        if (i == 8) return hfList[juce::jlimit(0, 7, (int) v("hfFreq"))];
        if (i == 11) return juce::Decibels::decibelsToGain(v("output") + v("master"));
        return v(knobs[i == 10 ? 6 : i].id);
    }
    void processBlock(juce::AudioBuffer<float>& buf, juce::MidiBuffer&) override {
        juce::ScopedNoDenormals nd;
        inPeak = buf.getMagnitude(0, buf.getNumSamples());
        for (int start = 0; start < buf.getNumSamples(); start += maxBlock)
            chunk(buf, start, juce::jmin(maxBlock, buf.getNumSamples() - start));
        outPeak = buf.getMagnitude(0, buf.getNumSamples());
    }
    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }
    const juce::String getName() const override { return "RAMOS EQ RR"; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    double getTailLengthSeconds() const override { return 0; }
    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram(int) override {}
    const juce::String getProgramName(int) override { return {}; }
    void changeProgramName(int, const juce::String&) override {}
    void getStateInformation(juce::MemoryBlock& m) override { if (auto x = state.copyState().createXml()) copyXmlToBinary(*x, m); }
    void setStateInformation(const void* d, int s) override { if (auto x = getXmlFromBinary(d, s)) state.replaceState(juce::ValueTree::fromXml(*x)); }
private:
    void chunk(juce::AudioBuffer<float>& buf, int start, int len) {
        const int n = juce::jmin(2, buf.getNumChannels());
        for (int c = 0; c < n; ++c)
            for (int i = 0; i < len; ++i) {
                dryLine.pushSample(c, buf.getSample(c, start + i));
                dry.setSample(c, i, dryLine.popSample(c));
            }
        juce::dsp::AudioBlock<float> block(buf.getArrayOfWritePointers(), (size_t) n, (size_t) start, (size_t) len);
        auto up = os->processSamplesUp(block);
        for (int i = 0; i < 12; ++i) sm[i].setTargetValue(target(i));
        const bool protect = v("protect") > 0.5f;
        const int total = (int) up.getNumSamples();
        for (int pos = 0; pos < total; pos += 32) {
            const int m = juce::jmin(32, total - pos);
            float a[11];
            for (int i = 0; i < 11; ++i) a[i] = sm[i].skip(m);
            // orden igual a knobs; 8 = hfFreq en Hz, 9 = hfGain, 11 = ganancia de salida
            rr::Params p { a[0], a[1], a[2], a[3], a[4], a[5], a[6] / 100.0, a[8], a[9], protect };
            for (int c = 0; c < n; ++c) ch[c].update(rate, p);
            for (int i = pos; i < pos + m; ++i) {
                const float g = sm[11].getNextValue();
                for (int c = 0; c < n; ++c) up.setSample(c, i, (float) ch[c].run(up.getSample(c, i)) * g);
            }
        }
        os->processSamplesDown(block);
        wet.setTargetValue(active() ? 1.0f : 0.0f);
        for (int i = 0; i < len; ++i) {
            const float w = wet.getNextValue();
            for (int c = 0; c < n; ++c) {
                const float d = dry.getSample(c, i);
                buf.setSample(c, start + i, d + w * (buf.getSample(c, start + i) - d));
            }
        }
    }
    rr::Channel ch[2];
    std::unique_ptr<juce::dsp::Oversampling<float>> os;
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::None> dryLine;
    juce::AudioBuffer<float> dry;
    juce::SmoothedValue<float> sm[12], wet;
    double rate = 96000; int maxBlock = 512;
};

const juce::Colour gold(0xffd9ad62);
struct Look : juce::LookAndFeel_V4 {
    Look() {
        setColour(juce::Slider::textBoxTextColourId, juce::Colours::white);
        setColour(juce::Slider::textBoxOutlineColourId, gold.withAlpha(0.4f));
        setColour(juce::TextButton::buttonColourId, juce::Colour(0xff222225));
        setColour(juce::TextButton::buttonOnColourId, juce::Colour(0xff6b5128));
    }
    void drawRotarySlider(juce::Graphics& g, int x, int y, int w, int h, float pos, float a0, float a1, juce::Slider&) override {
        auto r = juce::Rectangle<int>(x, y, w, h).toFloat();
        const float rad = juce::jmin(r.getWidth(), r.getHeight()) * 0.5f - 4, ang = a0 + pos * (a1 - a0);
        const auto c = r.getCentre();
        juce::Path arc; arc.addCentredArc(c.x, c.y, rad + 2, rad + 2, 0, a0, ang, true);
        g.setColour(gold); g.strokePath(arc, juce::PathStrokeType(2.5f));
        const float k = rad - 4;
        g.setGradientFill({juce::Colour(0xffb9b6b0), c.x - k, c.y - k, juce::Colour(0xff2b2a29), c.x + k, c.y + k, false});
        g.fillEllipse(c.x - k, c.y - k, 2*k, 2*k);
        g.setColour(juce::Colours::white);
        g.drawLine({c.getPointOnCircumference(k*0.4f, ang), c.getPointOnCircumference(k*0.95f, ang)}, 2.5f);
    }
};

struct Panel : juce::Component, juce::Timer {
    Proc& p; juce::Slider s[11]; juce::TextButton power{"POWER"}, bypass{"BYPASS"}, protect{"PROTECT"};
    std::unique_ptr<APVTS::SliderAttachment> sa[11]; std::unique_ptr<APVTS::ButtonAttachment> ba[3];
    float in = 0, out = 0;
    Panel(Proc& pr) : p(pr) {
        for (int i = 0; i < 11; ++i) {
            auto& k = knobs[i];
            s[i].setSliderStyle(juce::Slider::RotaryHorizontalVerticalDrag);
            s[i].setTextBoxStyle(juce::Slider::TextBoxBelow, false, 74, 18);
            addAndMakeVisible(s[i]); s[i].setBounds(k.x, k.y, k.size, k.size + 18);
            sa[i] = std::make_unique<APVTS::SliderAttachment>(p.state, k.id, s[i]);
            s[i].setDoubleClickReturnValue(true, k.def);
        }
        juce::TextButton* b[] = {&power, &bypass, &protect}; const char* ids[] = {"power","bypass","protect"};
        const juce::Rectangle<int> pos[] = {{220,405,90,40},{320,405,90,40},{540,305,110,30}};
        for (int i = 0; i < 3; ++i) {
            addAndMakeVisible(*b[i]); b[i]->setBounds(pos[i]); b[i]->setClickingTogglesState(true);
            ba[i] = std::make_unique<APVTS::ButtonAttachment>(p.state, ids[i], *b[i]);
        }
        setSize(720, 480); startTimerHz(24);
    }
    void timerCallback() override { in = juce::jmax(p.inPeak.load(), in*0.85f); out = juce::jmax(p.outPeak.load(), out*0.85f); repaint(0, 370, 720, 110); }
    void text(juce::Graphics& g, const juce::String& t, int x, int y, int w, float size, juce::Colour c) {
        g.setColour(c); g.setFont(juce::Font(juce::FontOptions(size, juce::Font::bold)));
        g.drawText(t, x, y, w, (int) size + 4, juce::Justification::centred);
    }
    void paint(juce::Graphics& g) override {
        g.fillAll(juce::Colour(0xff121214));
        g.setColour(gold.withAlpha(0.6f));
        g.drawRoundedRectangle(10, 70, 436, 290, 8, 1.5f); g.drawRoundedRectangle(456, 70, 254, 290, 8, 1.5f);
        g.drawRoundedRectangle(10, 370, 700, 100, 8, 1.5f);
        text(g, "RAMOS EQ RR", 0, 10, 720, 32, juce::Colours::white);
        text(g, "VOCAL BODY & PRESENCE EQUALIZER", 0, 46, 720, 12, gold);
        text(g, "BODY", 10, 80, 436, 18, gold); text(g, "PRESENCE & AIR", 456, 80, 254, 18, gold);
        for (auto& k : knobs) text(g, k.name, k.x - 10, k.y - 16, k.size + 20, 11, juce::Colours::white);
        meter(g, "INPUT", 25, in); meter(g, "OUTPUT", 525, out);
    }
    void meter(juce::Graphics& g, const char* name, int x, float level) {
        text(g, name, x, 385, 170, 12, juce::Colours::white);
        const float d = juce::Decibels::gainToDecibels(level, -48.0f);
        for (int i = 0; i < 24; ++i) {
            auto c = i > 20 ? juce::Colours::red : i > 17 ? juce::Colours::orange : juce::Colours::limegreen;
            g.setColour(d > -48.0f + 2.0f*i ? c : c.withAlpha(0.15f));
            g.fillRect(x + i*7, 410, 5, 16);
        }
    }
};

struct Editor : juce::AudioProcessorEditor {
    Look look; Panel panel;
    Editor(Proc& p) : AudioProcessorEditor(p), panel(p) {
        setLookAndFeel(&look); addAndMakeVisible(panel);
        setResizable(true, true); setResizeLimits(540, 360, 1440, 960);
        getConstrainer()->setFixedAspectRatio(1.5); setSize(720, 480);
    }
    ~Editor() override { setLookAndFeel(nullptr); }
    void resized() override { panel.setTransform(juce::AffineTransform::scale(getWidth() / 720.0f)); }
};
juce::AudioProcessorEditor* Proc::createEditor() { return new Editor(*this); }
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new Proc(); }
