#include <thread>
#include <stdio.h>
#include <chrono>
#include <condition_variable>  // Data synchronization
#include <mutex>               // Data synchronization
#include <queue>               // Data synchronization

#include <iostream>
#include <cmath>

#pragma warning(disable: 4996)
#include <pcl/visualization/cloud_viewer.h>
#include <pcl/io/io.h>
#include <pcl/io/pcd_io.h>

// ITFS-80 라이다의 SDK 라이브러리
#include "../src/itfs80.hpp"  // Hybo LiDAR ITFS-80에 맞는 라이브러리

// PCL 포인트 클라우드 XYZ RGB A
pcl::PointCloud<pcl::PointXYZRGBA>::Ptr scan[iTFS::max_device];

// 보정 벡터 (intrinsic calibration)
static float vec[240][320][3];

// 보정 파일을 읽어들이는 함수
int readIntrinsic(std::string file) {
    FILE* fp = fopen((const char*)file.c_str(), "rb");
    fread(vec, 1, sizeof(vec), fp);
    fclose(fp);
    return 0;
}

// 픽셀에 대한 깊이 벡터를 얻는 함수
inline pcl::PointXYZ getDepthVector(int x, int y) {
    int xIndex = x;
    int yIndex = y + (240 - 160) / 2;  // 세로 크기 조정
    return pcl::PointXYZ(vec[yIndex][xIndex][0], vec[yIndex][xIndex][1], vec[yIndex][xIndex][2]);
}

// 높이 맵의 최대/최소 값
constexpr float zMax = 1.5f;
constexpr float zMin = -1.5f;

// 2D 깊이 이미지를 3D 포인트 클라우드로 변환하는 함수
void transform(pcl::PointCloud<pcl::PointXYZRGBA>::Ptr dst, iTFS::img_t* lidar_data) {
    for (int _i = 0; _i < iTFS::max_col; _i++) {
        for (int _j = 0; _j < iTFS::max_row; _j++) {
            float depth = ((float)(lidar_data->img[_j][_i])) * 0.001f;
            pcl::PointXYZ depthVector = getDepthVector(_i, _j);

            int idx = _j * iTFS::max_col + _i;
            dst.get()->points[idx].x = depth * depthVector.z;
            dst.get()->points[idx].y = -depth * depthVector.x;
            dst.get()->points[idx].z = -depth * depthVector.y;

            float heightLevel = (dst.get()->points[idx].z - zMin) / (zMax - zMin);
            if (heightLevel > 0.99f) { heightLevel = 1.0f; }
            if (heightLevel < 0.01f) { heightLevel = 0.0f; }

            dst.get()->points[idx].r = 0xFF;
            dst.get()->points[idx].g = (int)(255.0f * heightLevel);
            dst.get()->points[idx].b = (int)(255.0f * heightLevel);
            dst.get()->points[idx].a = 0xFF;
        }
    }
}

// 곡률 계산 후 각도(도)로 변환하는 함수
float calculate_angle(int x, int y, pcl::PointCloud<pcl::PointXYZRGBA>::Ptr cloud) {
    if (x <= 0 || y <= 0 || x >= iTFS::max_col - 1 || y >= iTFS::max_row - 1) return 0.0f;

    pcl::PointXYZ p1 = cloud->points[(y - 1) * iTFS::max_col + (x - 1)];
    pcl::PointXYZ p2 = cloud->points[(y - 1) * iTFS::max_col + x];
    pcl::PointXYZ p3 = cloud->points[(y - 1) * iTFS::max_col + (x + 1)];

    pcl::PointXYZ p4 = cloud->points[y * iTFS::max_col + (x - 1)];
    pcl::PointXYZ p5 = cloud->points[y * iTFS::max_col + x];
    pcl::PointXYZ p6 = cloud->points[y * iTFS::max_col + (x + 1)];

    pcl::PointXYZ p7 = cloud->points[(y + 1) * iTFS::max_col + (x - 1)];
    pcl::PointXYZ p8 = cloud->points[(y + 1) * iTFS::max_col + x];
    pcl::PointXYZ p9 = cloud->points[(y + 1) * iTFS::max_col + (x + 1)];

    float dx = p6.x - p4.x;
    float dy = p7.z - p3.z;

    float curvature = std::sqrt(dx * dx + dy * dy);

    if (curvature > 0) {
        float angle_radians = std::atan2(dy, dx);
        float angle_degrees = angle_radians * 180.0f / M_PI;
        return angle_degrees;
    }
    return 0.0f;
}

// 그리드 그리기 함수
void drawGrid(pcl::visualization::PCLVisualizer::Ptr p, int x, int y, int z) {
    for (int i = 0; i < (2 * x + 1); i++) {
        char name[32] = "L00";
        name[2] = 0x21 + i;
        pcl::PointXYZ p1, p2;
        p1.x = i - x; p1.y = y; p1.z = z;
        p2.x = i - x; p2.y = -y; p2.z = z;
        p->addLine(p1, p2, 0.3, 0.3, 0.3, name);
    }
    for (int i = 0; i < (2 * y + 1); i++) {
        char name[32] = "L10";
        name[2] = 0x21 + i;
        pcl::PointXYZ p1, p2;
        p1.x = x; p1.y = i - y; p1.z = z;
        p2.x = -x; p2.y = i - y; p2.z = z;
        p->addLine(p1, p2, 0.3, 0.3, 0.3, name);
    }
}

// img_t 정의 (전역 데이터 보유)
static iTFS::img_t lidar_img_data[iTFS::max_device];

// 동기화 변수
static std::condition_variable lidar_cv;
static std::mutex lidar_cv_mutex;
static std::queue<int> lidar_q;

// LiDAR 데이터 핸들러 함수
static void lidar_data_handler(iTFS::device_t* device) {
    memcpy((void*)&lidar_img_data[device->idx], (const void*)device->data.img, sizeof(device->data.img));
    int idx = device->idx;
    std::lock_guard<std::mutex> lk(lidar_cv_mutex);
    lidar_q.push(idx);
    lidar_cv.notify_one();
}

// 메인 함수
int main(int argc, char* argv[]) {
    iTFS::LiDAR* ilidar;
    ilidar = new iTFS::LiDAR(lidar_data_handler, nullptr, nullptr);

    std::string calibFile = "../src/itfs-80.dat"; 
    readIntrinsic(calibFile);

    pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("LiDAR Viewer"));

    int point_cloud_size = iTFS::max_col * iTFS::max_row;
    for (int _i = 0; _i < iTFS::max_device; _i++) {
        scan[_i] = pcl::PointCloud<pcl::PointXYZRGBA>::Ptr(new pcl::PointCloud<pcl::PointXYZRGBA>);
        scan[_i].get()->points.resize(point_cloud_size);
    }

    drawGrid(viewer, 20, 20, -1);
    viewer->addCoordinateSystem(1.0);

    while (ilidar->Ready() != true) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    printf("[MESSAGE] LiDAR 준비 완료.\n");

    while (true) {
        std::unique_lock<std::mutex> lk(lidar_cv_mutex);
        lidar_cv.wait(lk, [] { return !lidar_q.empty(); });

        int idx = lidar_q.front();
        lidar_q.pop();

        transform(scan[idx], &lidar_img_data[idx]);

        pcl::visualization::PointCloudColorHandlerRGBAField<pcl::PointXYZRGBA> rgb(scan[idx]);
        viewer->removePointCloud("cloud");
        viewer->addPointCloud(scan[idx], rgb, "cloud");

        for (int i = 0; i < iTFS::max_row; i++) {
            for (int j = 0; j < iTFS::max_col; j++) {
                float angle = calculate_angle(j, i, scan[idx]);
                std::cout << "Angle at (" << j << ", " << i << "): " << angle << " degrees" << std::endl;
            }
        }
        viewer->spinOnce(100);
    }
    return 0;
}
