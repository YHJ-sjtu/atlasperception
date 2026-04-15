#include <stdio.h>
#include <iostream>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <time.h>
#include "HCNetSDK.h"

using namespace std;

#define DEV_IP "192.168.1.65"
#define DEV_PORT 8000
#define DEV_USER "admin"
#define DEV_PWD "Ship121!"

// 错误处理函数
void printError(const char* funcName) {
    printf("%s failed, error code: %d\n", funcName, NET_DVR_GetLastError());
}

// 获取当前时间字符串用于文件名
void getCurrentTimeStr(char* chTime) {
    time_t rawtime;
    struct tm* timeinfo;
    time(&rawtime);
    timeinfo = localtime(&rawtime);
    sprintf(chTime, "%04d%02d%02d%02d%02d%02d", 
            timeinfo->tm_year + 1900, timeinfo->tm_mon + 1, timeinfo->tm_mday,
            timeinfo->tm_hour, timeinfo->tm_min, timeinfo->tm_sec);
}

int main() {
    // ---------------------------------------
    // 初始化 SDK
    NET_DVR_Init();
    NET_DVR_SetConnectTime(2000, 1);
    NET_DVR_SetReconnect(10000, true);
    NET_DVR_SetLogToFile(3, "./sdkLog");

    // ---------------------------------------
    // 登录设备
    LONG lUserID;
    NET_DVR_USER_LOGIN_INFO struLoginInfo = {0};
    NET_DVR_DEVICEINFO_V40 struDeviceInfoV40 = {0};

    struLoginInfo.bUseAsynLogin = 0; // 同步登录
    strcpy(struLoginInfo.sDeviceAddress, DEV_IP); 
    struLoginInfo.wPort = DEV_PORT; 
    strcpy(struLoginInfo.sUserName, DEV_USER); 
    strcpy(struLoginInfo.sPassword, DEV_PWD); 

    printf("Logging in to %s...\n", DEV_IP);
    lUserID = NET_DVR_Login_V40(&struLoginInfo, &struDeviceInfoV40);
    if (lUserID < 0) {
        printError("NET_DVR_Login_V40");
        NET_DVR_Cleanup();
        return -1;
    }
    printf("Login successful! UserID: %d\n", lUserID);

    char timeStr[64];
    getCurrentTimeStr(timeStr);

    // ---------------------------------------
    // 抓取通道1 (可见光) 和通道2 (热成像) 图片
    NET_DVR_JPEGPARA jpegPara = {0};
    jpegPara.wPicSize = 0xff; // 0xff: 最高分辨率或者默认
    jpegPara.wPicQuality = 0; // 0: 最好

    char pic1Name[128];
    sprintf(pic1Name, "CH1_Visible_%s.jpg", timeStr);
    if (!NET_DVR_CaptureJPEGPicture(lUserID, 1, &jpegPara, pic1Name)) {
        printError("Capture Channel 1");
    } else {
        printf("Captured Channel 1 to %s\n", pic1Name);
    }

    char pic2Name[128];
    sprintf(pic2Name, "CH2_Thermal_%s.jpg", timeStr);
    if (!NET_DVR_CaptureJPEGPicture(lUserID, 2, &jpegPara, pic2Name)) {
        printError("Capture Channel 2");
    } else {
        printf("Captured Channel 2 to %s\n", pic2Name);
    }

    // ---------------------------------------
    // 配置全屏测温参数 (通过 ISAPI)
    printf("Configuring Full-screen Thermometry...\n");
    NET_DVR_XML_CONFIG_INPUT struInput = {0};
    struInput.dwSize = sizeof(struInput);
    NET_DVR_XML_CONFIG_OUTPUT struOutputParam = {0};
    struOutputParam.dwSize = sizeof(struOutputParam);

    char szUrl[512] = {0};
    sprintf(szUrl, "PUT /ISAPI/Thermal/channels/2/thermometry/pixelToPixelParam\r\n");

    const char* jsonParams = 
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<PixelToPixelParam version=\"2.0\" xmlns=\"http://www.hikvision.com/ver20/XMLSchema\">\n"
        "  <id>2</id>\n"
        "  <maxFrameRate>400</maxFrameRate>\n"
        "  <reflectiveEnable>false</reflectiveEnable>\n"
        "  <reflectiveTemperature>20.00</reflectiveTemperature>\n"
        "  <emissivity>0.98</emissivity>\n"
        "  <distance>3000</distance>\n"
        "  <refreshInterval>50</refreshInterval>\n"
        "  <distanceUnit>centimeter</distanceUnit>\n"
        "  <temperatureDataLength>4</temperatureDataLength>\n"
        "  <JpegPictureWithAppendData>\n"
        "    <jpegPicEnabled>true</jpegPicEnabled>\n"
        "    <visiblePicEnabled>true</visiblePicEnabled>\n"
        "  </JpegPictureWithAppendData>\n"
        "</PixelToPixelParam>";

    struInput.lpRequestUrl = szUrl;
    struInput.dwRequestUrlLen = strlen(szUrl);
    struInput.lpInBuffer = (void*)jsonParams;
    struInput.dwInBufferSize = strlen(jsonParams);

    char szOutput[8 * 1024] = {0};
    struOutputParam.lpOutBuffer = szOutput;
    struOutputParam.dwOutBufferSize = sizeof(szOutput);
    char szStatusBuff[1024] = {0};
    struOutputParam.lpStatusBuffer = szStatusBuff;
    struOutputParam.dwStatusSize = sizeof(szStatusBuff);

    if (!NET_DVR_STDXMLConfig(lUserID, &struInput, &struOutputParam)) {
        printError("NET_DVR_STDXMLConfig (Config Thermometry)");
    } else {
        printf("Thermometry configured successfully!\n");
    }

    // ---------------------------------------
    // 抓图及包含的全屏测温附加数据 (抓热图)
    printf("Capturing Full-screen Thermometry Data...\n");
    NET_DVR_JPEGPICTURE_WITH_APPENDDATA struJpegWithAppendData = {0};
    
    struJpegWithAppendData.pJpegPicBuff = new char[2 * 1024 * 1024];
    memset(struJpegWithAppendData.pJpegPicBuff, 0, 2 * 1024 * 1024);
    
    struJpegWithAppendData.pP2PDataBuff = new char[4 * 1024 * 1024]; // 保证足够大
    memset(struJpegWithAppendData.pP2PDataBuff, 0, 4 * 1024 * 1024);
    
    struJpegWithAppendData.pVisiblePicBuff = new char[10 * 1024 * 1024];
    memset(struJpegWithAppendData.pVisiblePicBuff, 0, 10 * 1024 * 1024);

    if (!NET_DVR_CaptureJPEGPicture_WithAppendData(lUserID, 2, &struJpegWithAppendData)) {
        printError("NET_DVR_CaptureJPEGPicture_WithAppendData");
    } else {
        printf("Captured Thermometry Data successfully!\n");
        printf("  - JPEG Pic Size: %d\n", struJpegWithAppendData.dwJpegPicLen);
        printf("  - Thermal Data Size: %d\n", struJpegWithAppendData.dwP2PDataLen);
        printf("  - Visible Pic Size: %d\n", struJpegWithAppendData.dwVisiblePicLen);

        char dataFilename[256];
        sprintf(dataFilename, "Thermometry_P2PData_%s.data", timeStr);
        if (struJpegWithAppendData.dwP2PDataLen > 0 && struJpegWithAppendData.pP2PDataBuff != NULL) {
            FILE* fData = fopen(dataFilename, "wb");
            if (fData) {
                fwrite(struJpegWithAppendData.pP2PDataBuff, struJpegWithAppendData.dwP2PDataLen, 1, fData);
                fclose(fData);
                printf("Saved thermal P2P data to %s\n", dataFilename);
            }
        }

        // 保存热图抓到的热成像图片
        if (struJpegWithAppendData.dwJpegPicLen > 0 && struJpegWithAppendData.pJpegPicBuff != NULL) {
            char picName[128];
            sprintf(picName, "Thermometry_ThermalPic_%s.jpg", timeStr);
            FILE* fPic = fopen(picName, "wb");
            if(fPic) {
                fwrite(struJpegWithAppendData.pJpegPicBuff, struJpegWithAppendData.dwJpegPicLen, 1, fPic);
                fclose(fPic);
            }
        }

        // ---------------------------------------
        // 解析测温数据
        printf("Parsing Thermometry Data...\n");
        if (struJpegWithAppendData.dwP2PDataLen > 0 && struJpegWithAppendData.dwJpegPicWidth > 0 && struJpegWithAppendData.dwJpegPicHeight > 0) {
            int width = struJpegWithAppendData.dwJpegPicWidth;
            int height = struJpegWithAppendData.dwJpegPicHeight;
            printf("Image dimensions: %dx%d\n", width, height);

            char csvFilename[256];
            sprintf(csvFilename, "Thermometry_ParsedResult_%s.csv", timeStr);
            FILE *fpCsv = fopen(csvFilename, "wb");
            if (fpCsv) {
                int expectedSize = width * height * 4;
                if ((int)struJpegWithAppendData.dwP2PDataLen >= expectedSize) {
                    char* pDataBuf = struJpegWithAppendData.pP2PDataBuff;
                    int iIndex = 0;
                    char temp[32] = {0};
                    float minTemp = 10000.0f;
                    float maxTemp = -10000.0f;

                    for (int y = 0; y < height; ++y) {
                        for (int x = 0; x < width; ++x) {
                            float fTemp = *((float*)(pDataBuf + iIndex));
                            fTemp = (9999 < fTemp) ? 9999 : ((-9999 > fTemp) ? -9999 : fTemp);

                            minTemp = (minTemp > fTemp) ? fTemp : minTemp;
                            maxTemp = (maxTemp > fTemp) ? maxTemp : fTemp;

                            sprintf(temp, "%.2f,", fTemp);
                            fwrite(temp, strlen(temp), 1, fpCsv);
                            iIndex += 4;
                        }
                        fwrite("\n", 1, 1, fpCsv);
                    }
                    printf("Parsed successfully. Min Temp: %.2f, Max Temp: %.2f\n", minTemp, maxTemp);
                    printf("Saved parsed data to %s\n", csvFilename);
                } else {
                    printf("Warning: P2PDataLen (%d) is smaller than expected %d\n", struJpegWithAppendData.dwP2PDataLen, expectedSize);
                }
                fclose(fpCsv);
            } else {
                printf("Failed to open CSV file for writing.\n");
            }
        }
    }

    // 清理内存
    delete[] struJpegWithAppendData.pJpegPicBuff;
    delete[] struJpegWithAppendData.pP2PDataBuff;
    delete[] struJpegWithAppendData.pVisiblePicBuff;

    // ---------------------------------------
    // 注销设备并清理
    printf("Logging out...\n");
    NET_DVR_Logout(lUserID);
    NET_DVR_Cleanup();

    printf("Done.\n");
    return 0;
}
