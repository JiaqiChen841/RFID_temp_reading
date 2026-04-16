#ifndef TEMP_CALI_DATA_H
#define TEMP_CALI_DATA_H

#include <stdint.h>

typedef struct {
    char epc[258];
    uint16_t code1;
    uint16_t temp1;
    uint16_t code2;
    uint16_t temp2;
} CalibrationData;

static const CalibrationData cali_data[] = {
    { "CA1012028000411000001920", 2321, 1118, 2549, 1416 },
    { "CA1012028000411000001921", 2346, 1118, 2576, 1416 },
    { "CA1012028000411000001919", 2320, 1118, 2547, 1416 },
    { "CA1012028000411000001889", 2351, 1118, 2581, 1416 }
    // Add more here...
};

static const int cali_data_size = sizeof(cali_data) / sizeof(cali_data[0]);

#endif 
