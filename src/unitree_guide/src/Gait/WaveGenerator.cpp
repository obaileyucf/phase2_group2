/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "Gait/WaveGenerator.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

namespace {
void sampleGait(double cyclePhase, double dutyFactor, const Vec4 &bias,
                Vec4 &phase, VecInt4 &contact)
{
    for (int i = 0; i < 4; ++i)
    {
        const double touchdown = bias(i);
        const double liftoff = touchdown + dutyFactor;
        const bool afterTouchdown = cyclePhase >= touchdown;
        const bool inStance = liftoff < 1.0
            ? afterTouchdown && cyclePhase < liftoff
            : afterTouchdown || cyclePhase < liftoff - 1.0;
        const double legPhase = cyclePhase - touchdown + (afterTouchdown ? 0.0 : 1.0);
        contact(i) = inStance ? 1 : 0;
        const double progress = inStance
            ? legPhase / dutyFactor
            : (legPhase - dutyFactor) / (1.0 - dutyFactor);
        phase(i) = std::clamp(progress, 0.0, 1.0);
    }
}
}

WaveGenerator::WaveGenerator(double period, double stancePhaseRatio, Vec4 bias)
    : _period(period), _stRatio(stancePhaseRatio), _bias(bias)
{

    if ((_stRatio >= 1) || (_stRatio <= 0))
    {
        std::cout << "[ERROR] The stancePhaseRatio of WaveGenerator should between (0, 1)" << std::endl;
        exit(-1);
    }

    for (int i(0); i < bias.rows(); ++i)
    {
        if ((bias(i) > 1) || (bias(i) < 0))
        {
            std::cout << "[ERROR] The bias of WaveGenerator should between [0, 1]" << std::endl;
            exit(-1);
        }
    }

    _switchStatus.setZero();
    _contactPast.setZero();
    _phasePast << 0.5, 0.5, 0.5, 0.5;
    _statusPast = WaveStatus::SWING_ALL;
}

WaveGenerator::~WaveGenerator()
{
}

void WaveGenerator::calcContactPhase(Vec4 &phaseResult, VecInt4 &contactResult, WaveStatus status, double simTime)
{
    if (!_startT || simTime < _lastT) {
        _startT = simTime;
        _switchStatus.setZero();
        _statusPast = WaveStatus::SWING_ALL;
    }
    _lastT = simTime;
    _passT = simTime - *_startT;

    calcWave(_phase, _contact, status);

    if (status != _statusPast)
    {
        if (_switchStatus.sum() == 0)
        {
            _switchStatus.setOnes();
        }
        calcWave(_phasePast, _contactPast, _statusPast);
        // two special case
        if ((status == WaveStatus::STANCE_ALL) && (_statusPast == WaveStatus::SWING_ALL))
        {
            _contactPast.setOnes();
        }
        else if ((status == WaveStatus::SWING_ALL) && (_statusPast == WaveStatus::STANCE_ALL))
        {
            _contactPast.setZero();
        }
    }

    if (_switchStatus.sum() != 0)
    {
        for (int i(0); i < 4; ++i)
        {
            if (_contact(i) == _contactPast(i))
            {
                _switchStatus(i) = 0;
            }
            else
            {
                _contact(i) = _contactPast(i);
                _phase(i) = _phasePast(i);
            }
        }
        if (_switchStatus.sum() == 0)
        {
            _statusPast = status;
        }
    }

    phaseResult = _phase;
    contactResult = _contact;
}

void WaveGenerator::resetProfile(const GaitProfile &profile)
{
    _period = profile.period;
    _stRatio = profile.dutyFactor;
    _bias = profile.touchdown;
    _startT.reset();
}

bool WaveGenerator::tryTransition(const GaitProfile &next, const VecInt4 &grounded,
                                  Vec4 &phase, VecInt4 &contact, bool allowTouchdown)
{
    if (_statusPast != WaveStatus::WAVE_ALL || _switchStatus.sum() != 0
        || !_startT || (contact.array() * grounded.array()).sum() < 2)
    {
        return false;
    }

    constexpr int phaseSamples = 200;
    constexpr double minSupportTime = 0.010;
    constexpr double minRemainingSwing = 0.065;
    const double nextStanceTime = next.period * next.dutyFactor;
    const double nextSwingTime = next.period * (1.0 - next.dutyFactor);
    double bestScore = std::numeric_limits<double>::infinity();
    double bestCycle = 0.0;

    for (int sample = 0; sample < phaseSamples; ++sample)
    {
        const double cycle = static_cast<double>(sample) / phaseSamples;
        Vec4 candidatePhase;
        VecInt4 candidateContact;
        sampleGait(cycle, next.dutyFactor, next.touchdown, candidatePhase, candidateContact);
        const int sharedSupport = (candidateContact.array() * contact.array()).sum();
        const int addedSupport = candidateContact.sum() - sharedSupport;
        if (sharedSupport < 2 || contact.sum() - sharedSupport > 1
            || addedSupport > (allowTouchdown ? 1 : 0))
        {
            continue;
        }

        bool compatible = true;
        double score = 0.0;
        for (int leg = 0; leg < 4; ++leg)
        {
            if (candidateContact(leg))
            {
                // A downshift may add a near-ground foot at the end of its swing.
                // Incoming stance must start near touchdown for that foot.
                compatible = grounded(leg)
                    && (1.0 - candidatePhase(leg)) * nextStanceTime >= minSupportTime;
                if (!contact(leg))
                {
                    compatible = compatible && phase(leg) >= 0.85
                        && candidatePhase(leg) <= 0.16;
                    const double remaining = 1.0 - phase(leg);
                    score += remaining * remaining + candidatePhase(leg) * candidatePhase(leg);
                }
            }
            else if (contact(leg))
            {
                // Walk and trot have different support counts. Release a foot only
                // near the end of its stance, at the start of the incoming swing.
                compatible = phase(leg) >= 0.80 && candidatePhase(leg) <= 0.10;
                score += candidatePhase(leg) * candidatePhase(leg);
            }
            else
            {
                const double remaining = (1.0 - candidatePhase(leg)) * nextSwingTime;
                // In the two-foot canter window one swing can be close to
                // touchdown. Use it only if the outgoing swing is also late.
                compatible = remaining >= minRemainingSwing
                    || (remaining >= 0.012 && phase(leg) >= 0.86);
                const double difference = phase(leg) - candidatePhase(leg);
                score += difference * difference;
            }
            if (!compatible)
            {
                break;
            }
        }
        if (compatible && score < bestScore)
        {
            bestScore = score;
            bestCycle = cycle;
        }
    }

    if (!std::isfinite(bestScore))
    {
        return false;
    }

    _period = next.period;
    _stRatio = next.dutyFactor;
    _bias = next.touchdown;
    _passT = bestCycle * _period;
    _startT = _lastT - _passT;
    sampleGait(bestCycle, _stRatio, _bias, phase, contact);
    return true;
}

float WaveGenerator::getTstance()
{
    return _period * _stRatio;
}

float WaveGenerator::getTswing()
{
    return _period * (1 - _stRatio);
}

float WaveGenerator::getT()
{
    return _period;
}

void WaveGenerator::calcWave(Vec4 &phase, VecInt4 &contact, WaveStatus status)
{
    if (status == WaveStatus::WAVE_ALL)
    {
        // Compare each leg's boundaries against the same cycle phase.
        // This keeps simultaneous touchdown and lift-off on the same tick.
        const double cyclePhase = std::fmod(_passT, _period) / _period;
        sampleGait(cyclePhase, _stRatio, _bias, phase, contact);
    }
    else if (status == WaveStatus::SWING_ALL)
    {
        contact.setZero();
        phase << 0.5, 0.5, 0.5, 0.5;
    }
    else if (status == WaveStatus::STANCE_ALL)
    {
        contact.setOnes();
        phase << 0.5, 0.5, 0.5, 0.5;
    }
}
