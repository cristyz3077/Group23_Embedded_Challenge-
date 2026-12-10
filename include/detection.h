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
                               bool valid = true);

void updateLED();

#endif