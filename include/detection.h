#ifndef DETECTION_H
#define DETECTION_H

enum DetectionState
{
    NORMAL,
    CANDIDATE,
    CONFIRMED
};

void setupDetection();

DetectionState updateDetection(float frequencyHz,
                               float amplitudeG,
                               float powerRatio,
                               float gyroAmplitude,
                               bool valid = true);

void updateLED();

#endif