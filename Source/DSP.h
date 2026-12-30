#pragma once
#include <cmath>
#include <algorithm>
namespace rr {
constexpr double PI = 3.14159265358979323846;
inline double db(double d) { return std::pow(10.0, d / 20.0); }

struct Biquad {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    double run(double x) { double y = b0*x + z1; z1 = b1*x - a1*y + z2; z2 = b2*x - a2*y; return y; }
    void set(double B0, double B1, double B2, double A0, double A1, double A2)
    { b0=B0/A0; b1=B1/A0; b2=B2/A0; a1=A1/A0; a2=A2/A0; }
    void shelf(double sr, double f, double gain, double q, bool high) {
        double A = std::pow(10.0, gain/40.0), w = 2*PI*std::min(f, sr*0.45)/sr, c = std::cos(w);
        double k = std::sin(w)/q * std::sqrt(A), s = high ? 1.0 : -1.0;
        set(A*((A+1)+s*(A-1)*c+k), -2*s*A*((A-1)+s*(A+1)*c), A*((A+1)+s*(A-1)*c-k),
            (A+1)-s*(A-1)*c+k, 2*s*((A-1)-s*(A+1)*c), (A+1)-s*(A-1)*c-k);
    }
    void bell(double sr, double f, double gain, double q) {
        double A = std::pow(10.0, gain/40.0), w = 2*PI*std::min(f, sr*0.45)/sr;
        double al = std::sin(w)/(2*q), c = std::cos(w);
        set(1+al*A, -2*c, 1-al*A, 1+al/A, -2*c, 1-al/A);
    }
    void highpass(double sr, double f) {
        double w = 2*PI*f/sr, c = std::cos(w), al = std::sin(w)/1.414;
        set((1+c)/2, -(1+c), (1+c)/2, 1+al, -2*c, 1-al);
    }
};

struct Params { double lowBoost, boostFreq, lowAtt, attFreq, highGain, highFreq, drive, hfFreq, hfGain; bool protect; };

struct Channel {
    Biquad low, att, high, air, det, pre;
    double envH = 0, envF = 0, dcX = 0, dcY = 0, aAtk = 0, aRel = 0, R = 0.999, gain = 1;
    Params p {};
    void prepare(double sr) {
        *this = Channel();
        aAtk = std::exp(-1.0/(0.001*sr)); aRel = std::exp(-1.0/(0.060*sr)); R = 1.0 - 2*PI*8.0/sr;
    }
    void update(double sr, const Params& n) {
        p = n;
        low.shelf(sr, n.boostFreq, n.lowBoost, 0.65, false);
        att.bell(sr, n.attFreq, n.lowAtt, 0.8);
        high.bell(sr, n.highFreq, n.highGain, 0.7);
        air.shelf(sr, n.hfFreq, n.hfGain, 0.6, true);
        det.highpass(sr, 5500.0); pre.highpass(sr, 5500.0);
    }
    double run(double x) {
        x = high.run(att.run(low.run(x)));
        // Saturacion suave ANTES del brillo, con ganancia unitaria en señales bajas
        const double k = 1.0 + 2.0*p.drive, bias = 0.15, t = std::tanh(k*bias);
        double sat = (std::tanh(k*(x + bias)) - t) / (k*(1.0 - t*t));
        x += p.drive * (sat - x);
        double y = x - dcX + R*dcY; dcX = x; dcY = y;
        const double dry = y; y = air.run(y);
        // Proteccion: reduce la banda alta solo cuando domina (eses, aspereza)
        double h = det.run(y), ah = std::abs(pre.run(dry)), af = std::abs(dry);
        envH = ah + (ah > envH ? aAtk : aRel)*(envH - ah);
        envF = af + (af > envF ? aAtk : aRel)*(envF - af);
        double target = 1.0;
        if (p.protect && p.hfGain > 0 && envH > 0.02) {
            double ratio = envH / (envF + 1e-9);
            if (ratio > 0.55) target = db(-std::min(6.0, (ratio - 0.55)*20.0) * std::min(1.0, p.hfGain/6.0));
        }
        gain = target + (target < gain ? aAtk : aRel)*(gain - target);
        return y - (1.0 - gain)*h;
    }
};
}
