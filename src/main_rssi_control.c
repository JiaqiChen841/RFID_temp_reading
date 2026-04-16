/**
 * Revised program for RSSI‑filtered temperature reading with power sweep per interrogation
 */
#include <serial_reader_imp.h>
#include <tm_reader.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <inttypes.h>
#include <tmr_utils.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <unistd.h>
#include <sys/time.h>
#define Sleep(ms) usleep((ms)*1000)
#endif
#include "temp_cali_data.h"

#define MAX_TAGS 5
#define POWER_STEP_DBM     100  // 1 dBm steps
#define RSSI_MIN           13
#define RSSI_MAX           18


typedef struct {
    char epcStr[258];
    char timestamp[64];
    float temperature;  
    float rssi;
    float imped;
    int valid;  // RSSI in range?
} TagReadResult;

#define usage()                                                                                 \
    {                                                                                           \
        errx(1, "Please provide valid reader URL, such as: reader-uri [--ant n]\n"              \
                "reader-uri : e.g., 'tmr:///COM1' or 'tmr:///dev/ttyS0/' or 'tmr://readerIP'\n" \
                "[--ant n] : e.g., '--ant 1'\n"                                                 \
                "Example: 'tmr:///com4' or 'tmr:///com4 --ant 1,2' \n");                        \
    }

void errx(int exitval, const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);

    exit(exitval);
}

void checkerr(TMR_Reader *rp, TMR_Status ret, int exitval, const char *msg)
{
    if (TMR_SUCCESS != ret)
    {
        errx(exitval, "Error %s: %s\n", msg, TMR_strerr(rp, ret));
    }
}

void serialPrinter(bool tx, uint32_t dataLen, const uint8_t data[],
                   uint32_t timeout, void *cookie)
{
    FILE *out = cookie;
    uint32_t i;

    fprintf(out, "%s", tx ? "Sending: " : "Received:");
    for (i = 0; i < dataLen; i++)
    {
        if (i > 0 && (i & 15) == 0)
        {
            fprintf(out, "\n         ");
        }
        fprintf(out, " %02x", data[i]);
    }
    fprintf(out, "\n");
}

void stringPrinter(bool tx, uint32_t dataLen, const uint8_t data[], uint32_t timeout, void *cookie)
{
    FILE *out = cookie;

    fprintf(out, "%s", tx ? "Sending: " : "Received:");
    fprintf(out, "%s\n", data);
}

void get_timestamp(char *timestamp, size_t len)
{
    SYSTEMTIME time;
    GetSystemTime(&time); // Get the current system time (UTC)

    snprintf(timestamp, len, "%04d-%02d-%02d %02d:%02d:%02d.%03d",
             time.wYear, time.wMonth, time.wDay,
             time.wHour, time.wMinute, time.wSecond, time.wMilliseconds);
}

void parseAntennaList(uint8_t *antenna, uint8_t *antennaCount, char *args)
{
    char *token = NULL;
    char *str = ",";
    uint8_t i = 0x00;
    int scans;

    /* get the first token */
    if (NULL == args)
    {
        fprintf(stdout, "Missing argument\n");
        usage();
    }

    token = strtok(args, str);
    if (NULL == token)
    {
        fprintf(stdout, "Missing argument after %s\n", args);
        usage();
    }

    while (NULL != token)
    {
#ifdef WIN32
        scans = sscanf(token, "%hh" SCNu8, &antenna[i]);
#else
        scans = sscanf(token, "%" SCNu8, &antenna[i]);
#endif
        if (1 != scans)
        {
            fprintf(stdout, "Can't parse '%s' as an 8-bit unsigned integer value\n", token);
            usage();
        }
        i++;
        token = strtok(NULL, str);
    }
    *antennaCount = i;
}

typedef struct
{
    uint8_t epcBuffer[128];     
    TMR_uint8List epc;

    uint8_t dataBuffer[258];    
    TMR_uint8List data;
} ReadMemoryResult;


#define MAX_READS_PER_TAG 3
#define MAX_TAGS 10



ULONGLONG nowMs()
{
#ifdef _WIN32
    return GetTickCount64();
#else {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (ULONGLONG)(tv.tv_sec * 1000ULL + tv.tv_usec / 1000ULL);
}
#endif
}
int all_tags_done(int tags[], int tagCount) {
    for (int i = 0; i < tagCount; i++) {
        if (!tags[i])
            return 0;
    }
    return 1;
}

int readMemoryBank(TMR_Reader *rp, uint8_t antennaCount, uint8_t *antennaList,
                    TMR_TagOp *op, TMR_TagFilter *filter,
                   TagReadResult *results,  // Output
                   int maxTags,
                   const char *readType)
{
    TMR_Status ret;
    TMR_ReadPlan plan;
    int numTagsRead = 0;
    int shortReadTimeMs = 100;

    // Setup read plan
    TMR_RP_init_simple(&plan, antennaCount, antennaList, TMR_TAG_PROTOCOL_GEN2, 1000);
    checkerr(rp, TMR_RP_set_filter(&plan, filter), 1, "setting tag filter");
    checkerr(rp, TMR_RP_set_tagop(&plan, op), 1, "setting tagop");
    checkerr(rp, TMR_paramSet(rp, TMR_PARAM_READ_PLAN, &plan), 1, "setting read plan");


    ret = TMR_read(rp, shortReadTimeMs, NULL);
    if (ret != TMR_SUCCESS && ret != TMR_ERROR_TAG_ID_BUFFER_FULL) {
        printf("Read error: %s\n", TMR_strerr(rp, ret));
        return -1;
    }

    TMR_TagReadData trd;
    uint8_t dataBuf[258], dataListBuf[258];
    TMR_uint8List dataList = { .list = dataListBuf, .max = sizeof(dataListBuf), .len = 0 };

    while (TMR_SUCCESS == TMR_hasMoreTags(rp)) {
        if (numTagsRead >= maxTags) break;

        TMR_TRD_init_data(&trd, sizeof(dataBuf), dataBuf);
        TMR_getNextTag(rp, &trd);
        TMR_executeTagOp(rp, op, filter, &dataList);

        TagReadResult *res = &results[numTagsRead++];
        TMR_bytesToHex(trd.tag.epc, trd.tag.epcByteCount, res->epcStr);
        SYSTEMTIME time;
        GetLocalTime(&time);
        snprintf(res->timestamp, sizeof(res->timestamp), "%04d-%02d-%02d %02d:%02d:%02d.%03d",
                 time.wYear, time.wMonth, time.wDay,
                 time.wHour, time.wMinute, time.wSecond, time.wMilliseconds);

        res->temperature = 0;  // Default to not available
        res->rssi = 0;  // Default to not available
        res->imped = 0;  // Default to not available

        // Optional: calculate temperature if needed
        if (strcmp(readType, "temp") == 0 && dataList.len >= 2) {
            const CalibrationData *matchedCali = NULL;
            for (int k = 0; k < cali_data_size; k++) {
                if (strcmp(res->epcStr, cali_data[k].epc) == 0) {
                    matchedCali = &cali_data[k];
                    break;
                }
            }
            // printf(matchedCali != NULL ? "Matched calibration data for EPC: %s\n" : "No calibration data found for EPC: %s\n", res->epcStr);
            uint16_t measured_code = (dataList.list[0] << 8) | dataList.list[1];
            // printf("Raw measured_code: %u (0x%04X)\n", measured_code, measured_code);
            if (matchedCali != NULL) {
                res->temperature = (1.0f / 10.0f) *
                    (((float)(matchedCali->temp2 - matchedCali->temp1) /
                    (matchedCali->code2 - matchedCali->code1)) *
                    (measured_code - matchedCali->code1) + matchedCali->temp1 - 800);
            }
        }        
        else if (strcmp(readType, "rssi") == 0 && dataList.len >= 2) {
            uint16_t raw_imped = (dataList.list[0] << 8) | dataList.list[1];
            uint16_t raw_rssi = (dataList.list[2] << 8) | dataList.list[3];

            res->imped = (float)raw_imped;
            res->rssi = (float)raw_rssi;
            res->valid = (raw_rssi >= RSSI_MIN && raw_rssi <= RSSI_MAX) ? 1 : 0;
            // printf("Raw RSSI: %u (0x%04X)\n", raw_rssi, raw_rssi);

            // printf("Raw RSSI bits: ");
            // for (int i = 15; i >= 0; i--) {
            //     printf("%d", (raw_rssi >> i) & 1);
            //     if (i % 4 == 0 && i != 0) {
            //         printf(" ");  // space every 4 bits for readability
            //     }
            // }
            // printf("\n");
        }
    }

    return numTagsRead;  // Total tags read
}

int main(int argc, char *argv[])
{
    char readerUri[256] = {0}, csvPath[512] = {0};
    long maxTime = 0;
    int powerMin = 0, powerMax = 0;
    uint8_t antennaCount = 0x0;
    uint8_t antennas[] = {1};

    if (argc < 5) usage();

    strcpy(readerUri, argv[1]);
    for (int i = 2; i + 1 < argc; i += 2) {
        if (!strcmp(argv[i], "--csv")) strcpy(csvPath, argv[i+1]);
        else if (!strcmp(argv[i], "--maxTime")) maxTime = atol(argv[i+1]);
        // else if (!strcmp(argv[i], "--interval")) intervalMs = atol(argv[i+1]);
        else if (!strcmp(argv[i], "--powerMin")) powerMin = atoi(argv[i+1]);
        else if (!strcmp(argv[i], "--powerMax")) powerMax = atoi(argv[i+1]);
        else usage();
    }
    if (!csvPath[0] || maxTime <= 0) usage();
    if (!powerMax) powerMax = 3000; // 30.0 dBm default
    if (!powerMin) powerMin = 1000; // 10.0 dBm default

    TMR_Reader r, *rp = &r;
    TMR_Status ret;

    checkerr(rp, TMR_create(rp, readerUri), 1, "create reader");
    checkerr(rp, TMR_connect(rp), 1, "connect reader");
    ret = TMR_reboot(rp);
    checkerr(rp, ret, 1, "Resetting reader");
    Sleep(2000);  // Wait 2 seconds (adjust if needed)
    ret = TMR_connect(rp);
    checkerr(rp, ret, 1, "Re-connecting reader after reset");

    if ((ret == TMR_ERROR_TIMEOUT) &&
        (TMR_READER_TYPE_SERIAL == rp->readerType))
    {
        uint32_t currentBaudRate;

        /* Start probing mechanism. */
        ret = TMR_SR_cmdProbeBaudRate(rp, &currentBaudRate);
        checkerr(rp, ret, 1, "Probe the baudrate");

        /* Set the current baudrate, so that
         * next TMR_Connect() call can use this baudrate to connect.
         */
        ret = TMR_paramSet(rp, TMR_PARAM_BAUDRATE, &currentBaudRate);
        checkerr(rp, ret, 1, "Setting baudrate");

        /* Connect using current baudrate */
        ret = TMR_connect(rp);
        checkerr(rp, ret, 1, "Connecting reader");
    }
    else
    {
        checkerr(rp, ret, 1, "Connecting reader");
    }



    TMR_Region region;
    region = TMR_REGION_NONE;
    ret = TMR_paramGet(rp, TMR_PARAM_REGION_ID, &region);
    checkerr(rp, ret, 1, "getting region");

    if (TMR_REGION_NONE == region)
    {
        TMR_RegionList regions;
        TMR_Region _regionStore[32];
        regions.list = _regionStore;
        regions.max = sizeof(_regionStore) / sizeof(_regionStore[0]);
        regions.len = 0;

        ret = TMR_paramGet(rp, TMR_PARAM_REGION_SUPPORTEDREGIONS, &regions);
        checkerr(rp, ret, __LINE__, "getting supported regions");

        if (regions.len < 1)
        {
            checkerr(rp, TMR_ERROR_INVALID_REGION, __LINE__, "Reader doesn't support any regions");
        }
        region = regions.list[0];
        ret = TMR_paramSet(rp, TMR_PARAM_REGION_ID, &region);
        checkerr(rp, ret, 1, "setting region");
    }

        TMR_uint32List freqList;
        uint32_t freq = 915000;  // Example: 915 MHz in kHz (adjust for your region)
        uint32_t freqs[] = { freq };

        freqList.list = freqs;
        freqList.len = 1;
        freqList.max = 1;

        TMR_paramSet(rp, TMR_PARAM_REGION_HOPTABLE, &freqList);
        TMR_uint32List currentFreqs;
        uint32_t freqsBuffer[32];  // Adjust size as needed

        currentFreqs.list = freqsBuffer;
        currentFreqs.max = sizeof(freqsBuffer) / sizeof(freqsBuffer[0]);

        TMR_paramGet(rp, TMR_PARAM_REGION_HOPTABLE, &currentFreqs);
        for (int i = 0; i < currentFreqs.len; i++) {
            printf("Hop Frequency %d: %u kHz\n", i, currentFreqs.list[i]);
        }

  


    // prepare tag ops and filters
    TMR_TagOp rssiOp, tempOp;
    TMR_TagFilter rssiFilter, tempFilter;
    uint8_t temp_mask[] = {0x00};
    uint8_t rssi_mask[] = {0x25}; //threshold for rssi >5

    ret = TMR_TF_init_gen2_select(&tempFilter,
                                false,                        // invert
                                TMR_GEN2_BANK_USER,           // memory bank
                                0xE0,                         // bit pointer
                                0,                            // mask length in bits
                                temp_mask);   
    checkerr(rp, ret, 1, "initializing Gen2 select filter");

    ret = TMR_TF_init_gen2_select(&rssiFilter,
                                false,                        // invert
                                TMR_GEN2_BANK_USER,           // memory bank
                                0xD0,                         // bit pointer
                                8,                            // mask length in bits
                                rssi_mask);   
    checkerr(rp, ret, 1, "initializing Gen2 select filter");

    TMR_String model;
    char str[64];
    uint8_t readLength = 0x00;
    model.value = str;
    model.max = 64;
    TMR_paramGet(rp, TMR_PARAM_VERSION_MODEL, &model);

    if ((0 == strcmp("M6e", model.value)) || (0 == strcmp("M6e PRC", model.value)) || (0 == strcmp("M6e Micro", model.value)) || (0 == strcmp("Mercury6", model.value)) || (0 == strcmp("Astra-EX", model.value)) || (0 == strcmp("M6e JIC", model.value)) || (0 == strcmp("Sargas", model.value)) || (0 == strcmp("Izar", model.value)))
    {
        /**
         * Specifying the readLength = 0 will retutrn full Memory bank data for any
         * tag read in case of M6e  and its Variants and M6 reader.
         **/
        readLength = 0;
    }
    else
    {
        /**
         * In other case readLen is minimum.i.e 2 words
         **/
        readLength = 2;
    }


    ret = TMR_TagOp_init_GEN2_ReadData(&rssiOp,(TMR_GEN2_BANK_RESERVED), // Reserved memory bank rssi
                            0x0C,                   
                            2);
    ret = TMR_TagOp_init_GEN2_ReadData(&tempOp,(TMR_GEN2_BANK_RESERVED), // Reserved memory bank temp
                            0x0E,                  
                                1);


    // open CSV
    SYSTEMTIME time;
    GetLocalTime(&time);
    char csvFilename[512];
    snprintf(csvFilename, sizeof(csvFilename), "%s/tag_readings_%04d%02d%02d_%02d%02d%02d.csv",
            csvPath,
            time.wYear, time.wMonth, time.wDay,
            time.wHour, time.wMinute, time.wSecond);

    // Open CSV file
    FILE *csvFile = fopen(csvFilename, "w");
    if (!csvFile) {
        fprintf(stderr, "Failed to open CSV file: %s\n", csvFilename);
        return -1;
        }
    fprintf(csvFile, "EPC,Power,Timestamp,RSSI,Temp\n");

    TagReadResult rssiResults[MAX_TAGS];
    TagReadResult tempResults[MAX_TAGS];
     while (1) {
        ULONGLONG interrogationStart = nowMs();
        char uniqueEPCs[MAX_TAGS][128] = {{0}};  // Stores unique EPCs seen so far
        int uniqueTagValid[MAX_TAGS] = {0};      // Tracks which EPCs have valid RSSI across sweeps
        int uniqueTagCount = 0;                  // Total number of unique tags detected
        int tagCount = 0;
  
     do {
        for (int p = powerMax; p >= powerMin; p -= POWER_STEP_DBM) {
            // Set reader power
            checkerr(rp, TMR_paramSet(rp, TMR_PARAM_RADIO_READPOWER, &p), 1, "set power");
            // Read RSSI and Temp
            tagCount = readMemoryBank(rp, antennaCount, antennas, &rssiOp, &rssiFilter,
                                      rssiResults, MAX_TAGS, "rssi");
            Sleep(10);
            readMemoryBank(rp, antennaCount, antennas, &tempOp, &tempFilter,
                           tempResults, MAX_TAGS, "temp");

            // For each tag read in this sweep:
            for (int i = 0; i < tagCount; i++) {
                int idx = -1;

                // Check whether this EPC is already in uniqueEPCs
                for (int k = 0; k < uniqueTagCount; k++) {
                    if (strcmp(uniqueEPCs[k], tempResults[i].epcStr) == 0) {
                        idx = k;
                        break;
                    }
                }

                // If new EPC, add it to uniqueEPCs
                if (idx == -1 && uniqueTagCount < MAX_TAGS) {
                    idx = uniqueTagCount++;
                    strcpy(uniqueEPCs[idx], tempResults[i].epcStr);
                }

                // If RSSI is valid, mark it and log
                if (rssiResults[i].valid && idx != -1 && uniqueTagValid[idx]!= 1) {
                    uniqueTagValid[idx] = 1;
                    fprintf(csvFile, "%s,%.2f,%s,%.1f,%.1f,%.1f\n",
                            tempResults[i].epcStr, (float)p / 100.0, tempResults[i].timestamp,
                            rssiResults[i].rssi, rssiResults[i].imped, tempResults[i].temperature);
                    printf("EPC: %s | P=%.2f dBm | %s | RSSI=%.1f | Imped=%.1f | Temp=%.1f\n",
                       tempResults[i].epcStr, (float)p / 100.0, tempResults[i].timestamp,
                       rssiResults[i].rssi, rssiResults[i].imped, tempResults[i].temperature);
                }

            }

            // Check whether all unique tags have valid RSSI
            int allDone = 1;
            for (int k = 0; k < uniqueTagCount; k++) {
                if (!uniqueTagValid[k]) {
                    allDone = 0;
                    break;
                }
            }

            // Stop sweep early if all tags are valid
            if (allDone && uniqueTagCount > 0) {
                break;
            }
        }
    } while (!all_tags_done(uniqueTagValid, uniqueTagCount) &&
             (nowMs() - interrogationStart < (ULONGLONG)maxTime));
      
    ULONGLONG elapsed = nowMs() - interrogationStart;
    if (elapsed < (ULONGLONG)maxTime) {
        Sleep((ULONGLONG)maxTime - elapsed);
    }
    printf("----------------------\n");

    }

    fclose(csvFile);
    TMR_destroy(rp);
    return 0;
}

// int main(int argc, char *argv[])
// {
//     TMR_Reader r, *rp;
//     TMR_Status ret;
// #ifdef TMR_ENABLE_UHF
//     TMR_Region region;
// #endif /* TMR_ENABLE_UHF */
//     uint8_t *antennaList = NULL;
//     uint8_t buffer[20];
//     uint8_t i;
//     uint8_t antennaCount = 0x0;
//     uint8_t antennas[] = {1};

  
//     TagReadResult rssiResults[MAX_TAGS];
//     TagReadResult tempResults[MAX_TAGS];


//     char csvBasePath[512] = "";
//     int16_t maxPower = 3000;  // Default to 30.0 dBm


//     if (argc < 2)
//     {
//         usage();
//     }

//     for (i = 2; i < argc; i += 2)
//     {
//         if (0x00 == strcmp("--ant", argv[i]))
//         {
//             if (NULL != antennaList)
//             {
//                 fprintf(stdout, "Duplicate argument: --ant specified more than once\n");
//                 usage();
//             }
//             parseAntennaList(buffer, &antennaCount, argv[i + 1]);
//             antennaList = buffer;
//         }
//         else if (0x00 == strcmp("--csv", argv[i]))
//         {
//             strncpy(csvBasePath, argv[i + 1], sizeof(csvBasePath) - 1);
//             csvBasePath[sizeof(csvBasePath) - 1] = '\0';
//         }
//         else if (0x00 == strcmp("--power", argv[i]))
//         {
//             maxPower = atoi(argv[i + 1]);
//         }
//         else
//         {
//             fprintf(stdout, "Argument %s is not recognized\n", argv[i]);
//             usage();
//         }
//     }
//     if (strlen(csvBasePath) == 0) {
//         fprintf(stderr, "CSV folder not specified. Use --csv <folder>\n");
//         return -1;
//     }

//     rp = &r;
//     ret = TMR_create(rp, argv[1]);
//     checkerr(rp, ret, 1, "creating reader");


//     ret = TMR_connect(rp);
//     ret = TMR_reboot(rp);
//     checkerr(rp, ret, 1, "Resetting reader");
//     Sleep(2000);  // Wait 2 seconds (adjust if needed)

//     ret = TMR_connect(rp);
//     checkerr(rp, ret, 1, "Re-connecting reader after reset");

//     /* MercuryAPI tries connecting to the module using default baud rate of 115200 bps.
//      * The connection may fail if the module is configured to a different baud rate. If
//      * that is the case, the MercuryAPI tries connecting to the module with other supported
//      * baud rates until the connection is successful using baud rate probing mechanism.
//      */
//     if ((ret == TMR_ERROR_TIMEOUT) &&
//         (TMR_READER_TYPE_SERIAL == rp->readerType))
//     {
//         uint32_t currentBaudRate;

//         /* Start probing mechanism. */
//         ret = TMR_SR_cmdProbeBaudRate(rp, &currentBaudRate);
//         checkerr(rp, ret, 1, "Probe the baudrate");

//         /* Set the current baudrate, so that
//          * next TMR_Connect() call can use this baudrate to connect.
//          */
//         ret = TMR_paramSet(rp, TMR_PARAM_BAUDRATE, &currentBaudRate);
//         checkerr(rp, ret, 1, "Setting baudrate");

//         /* Connect using current baudrate */
//         ret = TMR_connect(rp);
//         checkerr(rp, ret, 1, "Connecting reader");
//     }
//     else
//     {
//         checkerr(rp, ret, 1, "Connecting reader");
//     }

// #ifdef TMR_ENABLE_UHF
//     region = TMR_REGION_NONE;
//     ret = TMR_paramGet(rp, TMR_PARAM_REGION_ID, &region);
//     checkerr(rp, ret, 1, "getting region");

//     if (TMR_REGION_NONE == region)
//     {
//         TMR_RegionList regions;
//         TMR_Region _regionStore[32];
//         regions.list = _regionStore;
//         regions.max = sizeof(_regionStore) / sizeof(_regionStore[0]);
//         regions.len = 0;

//         ret = TMR_paramGet(rp, TMR_PARAM_REGION_SUPPORTEDREGIONS, &regions);
//         checkerr(rp, ret, __LINE__, "getting supported regions");

//         if (regions.len < 1)
//         {
//             checkerr(rp, TMR_ERROR_INVALID_REGION, __LINE__, "Reader doesn't support any regions");
//         }
//         region = regions.list[0];
//         ret = TMR_paramSet(rp, TMR_PARAM_REGION_ID, &region);
//         checkerr(rp, ret, 1, "setting region");
//     }

//         TMR_uint32List freqList;
//         uint32_t freq = 915000;  // Example: 915 MHz in kHz (adjust for your region)
//         uint32_t freqs[] = { freq };

//         freqList.list = freqs;
//         freqList.len = 1;
//         freqList.max = 1;

//         TMR_paramSet(rp, TMR_PARAM_REGION_HOPTABLE, &freqList);
//         TMR_uint32List currentFreqs;
//         uint32_t freqsBuffer[32];  // Adjust size as needed

//         currentFreqs.list = freqsBuffer;
//         currentFreqs.max = sizeof(freqsBuffer) / sizeof(freqsBuffer[0]);

//         TMR_paramGet(rp, TMR_PARAM_REGION_HOPTABLE, &currentFreqs);
//         for (int i = 0; i < currentFreqs.len; i++) {
//             printf("Hop Frequency %d: %u kHz\n", i, currentFreqs.list[i]);
//         }

  
//         //set and check the power

//         ret = TMR_paramSet(rp, TMR_PARAM_RADIO_READPOWER, &maxPower);
//         checkerr(rp, ret, 1, "Setting read power");
//         TMR_paramGet(rp, TMR_PARAM_RADIO_READPOWER, &maxPower);
//         printf("Max supported power: %.1f dBm\n", maxPower / 100.0);

//     {
//         TMR_TagOp rssiOp, tempOp;
//         TMR_TagFilter rssiFilter, tempFilter;
//         uint8_t temp_mask[] = {0x00};
//         uint8_t rssi_mask[] = {0x25}; //threshold for rssi >5

//         ret = TMR_TF_init_gen2_select(&tempFilter,
//                                     false,                        // invert
//                                     TMR_GEN2_BANK_USER,           // memory bank
//                                     0xE0,                         // bit pointer
//                                     0,                            // mask length in bits
//                                    temp_mask);   
//         checkerr(rp, ret, 1, "initializing Gen2 select filter");

//         ret = TMR_TF_init_gen2_select(&rssiFilter,
//                                     false,                        // invert
//                                     TMR_GEN2_BANK_USER,           // memory bank
//                                     0xD0,                         // bit pointer
//                                     8,                            // mask length in bits
//                                    rssi_mask);   
//         checkerr(rp, ret, 1, "initializing Gen2 select filter");


//         TMR_String model;
//         char str[64];
//         uint8_t readLength = 0x00;
//         model.value = str;
//         model.max = 64;
//         TMR_paramGet(rp, TMR_PARAM_VERSION_MODEL, &model);

//         if ((0 == strcmp("M6e", model.value)) || (0 == strcmp("M6e PRC", model.value)) || (0 == strcmp("M6e Micro", model.value)) || (0 == strcmp("Mercury6", model.value)) || (0 == strcmp("Astra-EX", model.value)) || (0 == strcmp("M6e JIC", model.value)) || (0 == strcmp("Sargas", model.value)) || (0 == strcmp("Izar", model.value)))
//         {
//             /**
//              * Specifying the readLength = 0 will retutrn full Memory bank data for any
//              * tag read in case of M6e  and its Variants and M6 reader.
//              **/
//             readLength = 0;
//         }
//         else
//         {
//             /**
//              * In other case readLen is minimum.i.e 2 words
//              **/
//             readLength = 2;
//         }

//         // Open CSV file
//         // char csvBasePath[512] = "C:\\Users\\yong\\Documents\\Xin\\RFID_temp_reading\\code_output\\temp_exp";
//         // Generate CSV filename with timestamp
//         SYSTEMTIME time;
//         GetLocalTime(&time);
//         char csvFilename[512];
//         snprintf(csvFilename, sizeof(csvFilename), "%s/tag_readings_%04d%02d%02d_%02d%02d%02d.csv",
//                 csvBasePath,
//                 time.wYear, time.wMonth, time.wDay,
//                 time.wHour, time.wMinute, time.wSecond);

//         // Open CSV file
//         FILE *csvFile = fopen(csvFilename, "w");
//         if (!csvFile) {
//             fprintf(stderr, "Failed to open CSV file: %s\n", csvFilename);
//             return -1;
//         }
//         fprintf(csvFile, "EPC,Timestamp,Data, DataType\n");

//         ret = TMR_TagOp_init_GEN2_ReadData(&rssiOp,(TMR_GEN2_BANK_RESERVED), // Reserved memory bank rssi
//                                 0x0D,                   
//                                 1);
//         ret = TMR_TagOp_init_GEN2_ReadData(&tempOp,(TMR_GEN2_BANK_RESERVED), // Reserved memory bank temp
//                                 0x0E,                  
//                                 1);


//         int32_t intervalMs = 1000;
//         int loopCount = 0;
//         int elapsed = 0;    
//         while (1){
//             ULONGLONG iterStart = GetTickCount64();

//             int numRssiTags = readMemoryBank(rp, antennaCount, antennaList, &rssiOp, &rssiFilter, rssiResults, MAX_TAGS, "rssi");
//             printf("\n--- RSSI Readings ---\n");
//             for (int i = 0; i < numRssiTags; i++) {
//                 printf("EPC: %s | Time: %s | RSSI: %.0f\n", rssiResults[i].epcStr, rssiResults[i].timestamp, rssiResults[i].rssi);
//                 fprintf(csvFile, "%s,,%s,%.0f,%s\n", rssiResults[i].epcStr, rssiResults[i].timestamp, rssiResults[i].rssi, "rssi");
//             }
//             Sleep(10); // Sleep to avoid overwhelming the reader
//             int numTempTags = readMemoryBank(rp, antennaCount, antennaList, &tempOp, &tempFilter, tempResults, MAX_TAGS, "temp");
//             for (int i = 0; i < numTempTags; i++) {
//                 printf("EPC: %s | Time: %s | Temp: %.2f°C\n", tempResults[i].epcStr, tempResults[i].timestamp, tempResults[i].temperature);
//                 fprintf(csvFile, "%s,,%s,%.2f,%s\n", tempResults[i].epcStr, tempResults[i].timestamp, tempResults[i].temperature, "temp");
//             }
//             ULONGLONG iterEnd = GetTickCount64();
//             int iterElapsed = (int)(iterEnd - iterStart);
//             elapsed += iterElapsed;

//             if (iterElapsed < intervalMs) {
//                 Sleep(intervalMs - iterElapsed);
//             }
//         }



//     }
// #endif /* TMR_ENABLE_UHF */

//     TMR_destroy(rp);
//     return 0;
// }
