/**
 * Sample program that reads all memory bank data of GEN2 tags
 * and prints the data.
 * @file readallmembanks-GEN2.c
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
#include <windows.h>
#include "temp_cali_data.h"

#if WIN32
#define snprintf sprintf_s
#endif


/* Enable this to use transportListener */
#ifndef USE_TRANSPORT_LISTENER
#define USE_TRANSPORT_LISTENER 0
#endif

// #define TMR_ENABLE_UHF 1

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

#ifdef TMR_ENABLE_UHF
typedef struct
{
    uint8_t epcBuffer[128];     
    TMR_uint8List epc;

    uint8_t dataBuffer[258];    
    TMR_uint8List data;
} ReadMemoryResult;


#define MAX_READS_PER_TAG 3
#define MAX_TAGS 10

typedef struct
{
    char timestamp[64];
    uint8_t data[258];
    int dataLen;
} TagReadRecord;

typedef struct
{
    uint8_t epc[128];
    int epcLen;
    TagReadRecord records[MAX_READS_PER_TAG];
    int numReads;
} TagRecord;

static int findTagIndex(TMR_TagReadData *trd, TagRecord *tagRecords, int numTags) {
    for (int i = 0; i < numTags; i++) {
        if (trd->tag.epcByteCount == tagRecords[i].epcLen &&
            memcmp(trd->tag.epc, tagRecords[i].epc, trd->tag.epcByteCount) == 0) {
            return i;
        }
    }
    return -1;
}

static void fillTimestamp(char *timestamp, size_t size) {
    SYSTEMTIME time;
    GetLocalTime(&time);
    snprintf(timestamp, size, "%04d-%02d-%02d %02d:%02d:%02d.%03d",
             time.wYear, time.wMonth, time.wDay,
             time.wHour, time.wMinute, time.wSecond, time.wMilliseconds);
}
int readMemBanksFast(TMR_Reader *rp, uint8_t antennaCount, uint8_t *antennaList,
                     TMR_TagOp *op, TMR_TagFilter *filter,
                     TagRecord *tagRecords, int maxTags,
                     int totalReadTimeMs, int intervalMs, const char *csvBasePath, const char *readingType) 
{
    TMR_ReadPlan plan;
    TMR_Status ret;
    int numUniqueTags = 0;
    int shortReadTimeMs = 50;  // Short read time for faster response

    // Generate CSV filename with timestamp
    SYSTEMTIME time;
    GetLocalTime(&time);
    char csvFilename[512];
    snprintf(csvFilename, sizeof(csvFilename), "%s/tag_readings_%04d%02d%02d_%02d%02d%02d.csv",
             csvBasePath,
             time.wYear, time.wMonth, time.wDay,
             time.wHour, time.wMinute, time.wSecond);

     // Open CSV file
    FILE *csvFile = fopen(csvFilename, "w");
    if (!csvFile) {
        fprintf(stderr, "Failed to open CSV file: %s\n", csvFilename);
        return -1;
    }
    if (strcmp(readingType, "temp") == 0) {
        fprintf(csvFile, "EPC,Data,Timestamp,Temperature\n");
    } else {
        fprintf(csvFile, "EPC,Data,Timestamp\n");
    }

    TMR_RP_init_simple(&plan, antennaCount, antennaList, TMR_TAG_PROTOCOL_GEN2, 1000);
    checkerr(rp, TMR_RP_set_filter(&plan, filter), 1, "setting tag filter");
    checkerr(rp, TMR_RP_set_tagop(&plan, op), 1, "setting tagop");
    checkerr(rp, TMR_paramSet(rp, TMR_PARAM_READ_PLAN, &plan), 1, "setting read plan");

    ULONGLONG startTime = GetTickCount64();

    while ((int)(GetTickCount64() - startTime) < totalReadTimeMs) {
        ULONGLONG iterStart = GetTickCount64();

        // Reset read status for this interval
        for (int i = 0; i < numUniqueTags; i++) {
            tagRecords[i].numReads = 0;
        }

        while (1) {
            ret = TMR_read(rp, shortReadTimeMs, NULL);
            if (ret != TMR_SUCCESS && ret != TMR_ERROR_TAG_ID_BUFFER_FULL) {
                checkerr(rp, ret, 1, "reading tags");
            }

            TMR_TagReadData trd;
            uint8_t dataBuf[258], dataListBuf[258];
            TMR_uint8List dataList = { .list = dataListBuf, .max = sizeof(dataListBuf), .len = 0 };

            int newTagRead = 0;
            float actual_temp = 0.0f;
            while (TMR_SUCCESS == TMR_hasMoreTags(rp)) {
                checkerr(rp, TMR_TRD_init_data(&trd, sizeof(dataBuf), dataBuf), 1, "init tag read data");
                checkerr(rp, TMR_getNextTag(rp, &trd), 1, "getting tag");

                int tagIndex = findTagIndex(&trd, tagRecords, numUniqueTags);
                if (tagIndex == -1 && numUniqueTags < maxTags) {
                    tagIndex = numUniqueTags++;
                    tagRecords[tagIndex].epcLen = trd.tag.epcByteCount;
                    memcpy(tagRecords[tagIndex].epc, trd.tag.epc, trd.tag.epcByteCount);
                    tagRecords[tagIndex].numReads = 0;
                }

                if (tagIndex != -1 && tagRecords[tagIndex].numReads == 0) {
                    checkerr(rp, TMR_executeTagOp(rp, op, filter, &dataList), 1, "executing tag op");
                    TagReadRecord *rec = &tagRecords[tagIndex].records[0];  // Only keep one read per interval
                    rec->dataLen = dataList.len;
                    memcpy(rec->data, dataList.list, dataList.len);
                    fillTimestamp(rec->timestamp, sizeof(rec->timestamp));
                    tagRecords[tagIndex].numReads = 1;
                    newTagRead = 1;

                    // Convert EPC to string
                    char epcStr[258] = {0};
                    TMR_bytesToHex(trd.tag.epc, trd.tag.epcByteCount, epcStr);

                    const CalibrationData *matchedCali = NULL;
                    for (int k = 0; k < cali_data_size; k++) {
                        if (strcmp(epcStr, cali_data[k].epc) == 0) {
                            matchedCali = &cali_data[k];
                            break;
                        }
                    }

                    
                    // Write to CSV
                    fprintf(csvFile, "\"%s\",\"", epcStr);
                    for (int j = 0; j < rec->dataLen; j++) {
                        fprintf(csvFile, "%02X ", rec->data[j]);
                    }
                    fprintf(csvFile, "\",\"%s\"", rec->timestamp);

                    if (strcmp(readingType, "temp") == 0 && rec->dataLen >= 2 && matchedCali != NULL) {
                        uint16_t measured_code = (rec->data[0] << 8) | rec->data[1];
                        actual_temp = (1.0f / 10.0f) *
                            (((float)(matchedCali->temp2 - matchedCali->temp1) / 
                            (matchedCali->code2 - matchedCali->code1)) *
                            (measured_code - matchedCali->code1) + matchedCali->temp1 - 800);
                        fprintf(csvFile, ",%.2f", actual_temp);
                    } else if (strcmp(readingType, "temp") == 0) {
                        fprintf(csvFile, ",N/A");
                        actual_temp = 0.0f; // Default value if no calibration data found
                    }

                    fprintf(csvFile, "\n");

                    printf("| Time: %s", rec->timestamp);
                    printf("| Tag EPC: ");
                    for (int j = 0; j < trd.tag.epcByteCount; j++) {
                        printf("%02X", trd.tag.epc[j]);
                    }
                    printf(" | Temp (deg): %f \n", actual_temp);

                }
            }
            // Stop reading if all tags have been read once in this interval
            int allTagsRead = 1;
            for (int i = 0; i < numUniqueTags; i++) {
                if (tagRecords[i].numReads == 0) {
                    allTagsRead = 0;
                    break;
                }
            }

            if (allTagsRead || !newTagRead) {
                break;  // Done for this interval
            }
        }
            // Wait to maintain interval duration
            ULONGLONG iterEnd = GetTickCount64();
            int iterElapsed = (int)(iterEnd - iterStart);
            if (iterElapsed < intervalMs) {
                Sleep(intervalMs - iterElapsed);
                }
        }
    fclose(csvFile);
    printf("CSV file saved: %s\n", csvFilename);
    return numUniqueTags;
    
}
#endif /* TMR_ENABLE_UHF */

int main(int argc, char *argv[])
{
    TMR_Reader r, *rp;
    TMR_Status ret;
#ifdef TMR_ENABLE_UHF
    TMR_Region region;
    TMR_ReadPlan plan;
    TMR_TagFilter filter;
    TMR_TagReadData trd;
    char epcString[128];
#endif /* TMR_ENABLE_UHF */
    uint8_t *antennaList = NULL;
    uint8_t buffer[20];
    uint8_t i;
    uint8_t antennaCount = 0x0;
    uint8_t antennas[] = {1};
    int32_t duration = 30;
    int32_t interval = 6;  
    int32_t elapsed = 0;
  
    TagRecord tempRecords[MAX_TAGS];


#if USE_TRANSPORT_LISTENER
    TMR_TransportListenerBlock tb;
#endif

    if (argc < 2)
    {
        usage();
    }

    for (i = 2; i < argc; i += 2)
    {
        if (0x00 == strcmp("--ant", argv[i]))
        {
            if (NULL != antennaList)
            {
                fprintf(stdout, "Duplicate argument: --ant specified more than once\n");
                usage();
            }
            parseAntennaList(buffer, &antennaCount, argv[i + 1]);
            antennaList = buffer;
        }
        else
        {
            fprintf(stdout, "Argument %s is not recognized\n", argv[i]);
            usage();
        }
    }

    rp = &r;
    ret = TMR_create(rp, argv[1]);
    checkerr(rp, ret, 1, "creating reader");


    ret = TMR_connect(rp);
    /* MercuryAPI tries connecting to the module using default baud rate of 115200 bps.
     * The connection may fail if the module is configured to a different baud rate. If
     * that is the case, the MercuryAPI tries connecting to the module with other supported
     * baud rates until the connection is successful using baud rate probing mechanism.
     */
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

#ifdef TMR_ENABLE_UHF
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

    {
        TMR_TagOp tempTagOp;
        TMR_String model;
        char str[64];
        uint8_t readLength = 0x00;
        model.value = str;
        model.max = 64;



        //temperature reading setting 
        TMR_TagFilter selectFilter;
        uint8_t mask[] = {0x00};
        ret = TMR_TF_init_gen2_select(&selectFilter,
                                    false,                        // invert
                                    TMR_GEN2_BANK_USER,           // memory bank
                                    0xE0,                         // bit pointer
                                    0,                            // mask length in bits
                                   mask);   
        checkerr(rp, ret, 1, "initializing Gen2 select filter");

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


        // read the temperature from the tag
        ret = TMR_TagOp_init_GEN2_ReadData(&tempTagOp,(TMR_GEN2_BANK_RESERVED), // Reserved memory bank
                                0x0E,                   // Word address = 14 (0xE)
                                1);
        // readMemBank(rp, antennaCount, antennaList, &tagop,  &selectFilter, &results[0]);
        int tagCount_temp = readMemBanksFast(rp, antennaCount, antennaList, &tempTagOp, &selectFilter,
                                            tempRecords, MAX_TAGS, 300,300, "C:\\Users\\yong\\Documents\\Xin\\RFID_temp_reading\\code_output\\temp_exp","temp");



    }
#endif /* TMR_ENABLE_UHF */

    TMR_destroy(rp);
    return 0;
}
