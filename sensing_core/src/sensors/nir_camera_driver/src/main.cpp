#include <stdio.h>
#include <iostream>
#include <string>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <vector>
#include <cstdint>
#include <sys/stat.h>
#include "HCNetSDK.h"
#include <opencv2/opencv.hpp>

using namespace std;

#define DEV_IP "192.168.1.65"
#define DEV_PORT 8000
#define DEV_USER "admin"
#define DEV_PWD "Ship121!"

// 错误处理函数
void printError(const char* funcName) {
    printf("%s failed, error code: %d\n", funcName, NET_DVR_GetLastError());
}

std::string joinPath(const std::string& dir, const std::string& name) {
    if (dir.empty() || dir == ".") {
        return name;
    }
    if (dir.back() == '/') {
        return dir + name;
    }
    return dir + "/" + name;
}

std::string getOutputDir() {
    const char* env = getenv("NIR_OUTPUT_DIR");
    if (env != nullptr && strlen(env) > 0) {
        return std::string(env);
    }
    return std::string(".");
}

void ensureDir(const std::string& dir) {
    struct stat st {};
    if (stat(dir.c_str(), &st) != 0) {
        mkdir(dir.c_str(), 0755);
    }
}

int main() {
    // 使 stdout 以二进制方式无缓冲输出，仅用于发送数据包；所有日志改写到 stderr
    setvbuf(stdout, NULL, _IONBF, 0);
    std::string outputDir = getOutputDir();
    ensureDir(outputDir);
    std::string logDir = joinPath(outputDir, "sdkLog");
    ensureDir(logDir);
    // 采集间隔(秒)，支持通过环境变量 NIR_CAPTURE_INTERVAL 调整
    const char* env_interval = getenv("NIR_CAPTURE_INTERVAL");
    double capture_interval = 0.2; // 默认 0.2s
    if (env_interval != nullptr) {
        try {
            capture_interval = atof(env_interval);
            if (capture_interval <= 0) capture_interval = 0.2;
        } catch (...) {
            capture_interval = 0.2;
        }
    }
    // ---------------------------------------
    // 初始化 SDK
    NET_DVR_Init();
    NET_DVR_SetConnectTime(2000, 1);
    NET_DVR_SetReconnect(10000, true);
    NET_DVR_SetLogToFile(3, const_cast<char*>(logDir.c_str()));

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

    lUserID = NET_DVR_Login_V40(&struLoginInfo, &struDeviceInfoV40);
    if (lUserID < 0) {
        fprintf(stderr, "NET_DVR_Login_V40 failed, error code: %d\n", NET_DVR_GetLastError());
        NET_DVR_Cleanup();
        return -1;
    }

    // ---------------------------------------
    // 配置全屏测温参数 (通过 ISAPI)
    fprintf(stderr, "Configuring Full-screen Thermometry...\n");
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
        NET_DVR_Logout(lUserID);
        NET_DVR_Cleanup();
        return -1;
    } else {
        fprintf(stderr, "Thermometry configured successfully!\n");
    }

    // ---------------------------------------
    // 抓图及包含的全屏测温附加数据 (抓热图)
    fprintf(stderr, "Capturing Full-screen Thermometry Data...\n");
    NET_DVR_JPEGPICTURE_WITH_APPENDDATA struJpegWithAppendData = {0};
    
    struJpegWithAppendData.pJpegPicBuff = new char[2 * 1024 * 1024];
    memset(struJpegWithAppendData.pJpegPicBuff, 0, 2 * 1024 * 1024);
    
    struJpegWithAppendData.pP2PDataBuff = new char[4 * 1024 * 1024]; // 保证足够大
    memset(struJpegWithAppendData.pP2PDataBuff, 0, 4 * 1024 * 1024);
    
    struJpegWithAppendData.pVisiblePicBuff = new char[10 * 1024 * 1024];
    memset(struJpegWithAppendData.pVisiblePicBuff, 0, 10 * 1024 * 1024);

    // 改为持续采集/持续输出循环
    while (true) {
        // 清零缓冲区
        memset(struJpegWithAppendData.pJpegPicBuff, 0, 2 * 1024 * 1024);
        memset(struJpegWithAppendData.pP2PDataBuff, 0, 4 * 1024 * 1024);
        memset(struJpegWithAppendData.pVisiblePicBuff, 0, 10 * 1024 * 1024);

        if (!NET_DVR_CaptureJPEGPicture_WithAppendData(lUserID, 2, &struJpegWithAppendData)) {
            printError("NET_DVR_CaptureJPEGPicture_WithAppendData");
            // 写错误信息到 stderr，但不退出，尝试继续
            fprintf(stderr, "Capture failed, retrying...\n");
        } else {
            uint32_t width = struJpegWithAppendData.dwJpegPicWidth;
            uint32_t height = struJpegWithAppendData.dwJpegPicHeight;
            uint32_t jpeg_len = struJpegWithAppendData.dwJpegPicLen;
            uint32_t vis_len = struJpegWithAppendData.dwVisiblePicLen;
            uint32_t raw_count = (struJpegWithAppendData.dwP2PDataLen / 4);

            const char magic[6] = {'N','I','R','P','K','T'};
            uint32_t version = 1;
            // header: magic(6) + version + jpeg_len + vis_len + raw_count + width + height
            fwrite(magic, 1, 6, stdout);
            fwrite(&version, sizeof(uint32_t), 1, stdout);
            fwrite(&jpeg_len, sizeof(uint32_t), 1, stdout);
            fwrite(&vis_len, sizeof(uint32_t), 1, stdout);
            fwrite(&raw_count, sizeof(uint32_t), 1, stdout);
            fwrite(&width, sizeof(uint32_t), 1, stdout);
            fwrite(&height, sizeof(uint32_t), 1, stdout);

            if (jpeg_len > 0 && struJpegWithAppendData.pJpegPicBuff) {
                fwrite(struJpegWithAppendData.pJpegPicBuff, 1, jpeg_len, stdout);
            }
            if (vis_len > 0 && struJpegWithAppendData.pVisiblePicBuff) {
                fwrite(struJpegWithAppendData.pVisiblePicBuff, 1, vis_len, stdout);
            }
            if (raw_count > 0 && struJpegWithAppendData.pP2PDataBuff) {
                fwrite(struJpegWithAppendData.pP2PDataBuff, 1, raw_count * 4, stdout);
            }
            // flush to ensure parent sees data promptly
            fflush(stdout);
        }

        // sleep for configured interval
        if (capture_interval > 0) {
            usleep((useconds_t)(capture_interval * 1e6));
        }
    }

    // 清理内存
    delete[] struJpegWithAppendData.pJpegPicBuff;
    delete[] struJpegWithAppendData.pP2PDataBuff;
    delete[] struJpegWithAppendData.pVisiblePicBuff;

    // ---------------------------------------
    // 注销设备并清理
    fprintf(stderr, "Logging out...\n");
    NET_DVR_Logout(lUserID);
    NET_DVR_Cleanup();

    fprintf(stderr, "Done.\n");
    return 0;
}
