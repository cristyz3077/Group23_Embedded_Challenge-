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
                               bool valid = true);

void updateLED();

#endif