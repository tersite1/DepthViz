<div align="center">

![DepthViz](https://github.com/tersite1/tersite1/assets/160453556/22ee6303-6314-4efc-881e-060163410171)

# DepthViz

**Simple Point Cloud Scanner with LiDAR on iPhone**

[![App Store](https://img.shields.io/badge/App%20Store-Available-blue)](https://apps.apple.com/app/depthviz/id6754522044)
[![License](https://img.shields.io/badge/License-CC%20BY--NC--ND%204.0-lightgrey.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-iOS%2018.0%2B%20%C2%B7%20LiDAR%20iPhone-lightgrey)]()


We're currently in the process of licensing, and we're interested in further collaborations. For academic collaborations or business contacts, please contact minsukjang@kaist.ac.kr. The current code only uses Apple's native libraries.



<p align="center">  
  <img src="https://github.com/tersite1/DepthViz/blob/main/launch.png?raw=true" height="540">
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  <img src="https://github.com/tersite1/tersite1/assets/160453556/08cccf5e-2763-4005-8299-e4865d256547" height="540">
</p>


</div>

## Overview

DepthViz is an iOS application that transforms your iPhone into a professional-grade point cloud scanner by integrating **LiDAR sensor**, **camera**, and **IMU sensor** data. Designed for iPhone 12 Pro and newer models, DepthViz is the first LiDAR scanner application developed in Korea, offering robust 3D data capture and management capabilities.

---

## 🚀 Latest Release: 2.0

**Release Date:** March 2026

**What's New:**
- Completely revamped UI/UX design for smoother navigation
- Major performance and stability improvements
- Fixed scanning & file management bugs
- Now available on the [App Store](https://apps.apple.com/app/depthviz/id6754522044) 🎉
- 2.2 Released. Update via the App Store.
---

## 🏅 Awards & Recognition

- **KR Patent Granted** — LiDAR Micro Mobile Mapping System (Application 10-2024-0130327)
- **Yonsei Student ICEE Challenge 2024** — Winner
- **World Robo Festa 2025** — Chungcheongnamdo, Winner

---

## ✨ Key Features

### 📱 Accessible 3D Sensing
With LiDAR technology now integrated into iPhone 14 Pro and newer models, advanced 3D sensing is accessible to everyone. DepthViz makes it easy to capture, process, and explore detailed spatial data.

<img width="1052" alt="lidar_example" src="https://github.com/tersite1/tersite1/assets/160453556/a3d51ee4-f032-4065-95e9-f1abbd1b34b1">

### 🎯 Advanced Point Cloud Scanning
- Capture detailed 3D point clouds of objects and environments
- High-accuracy fusion of LiDAR, RGB, and IMU data for precise spatial reconstruction

### 📂 Project-Based File Management
- Organize scans under dedicated projects
- View point cloud data directly on your iPhone
- Share or delete files with ease

### 🔮 Planned Features
- Integrated PLY file viewer for in-app 3D visualization
- Cloud sync for storing and sharing scans across devices

---

## 🎬 Demo Video

[![Watch Demo](https://img.youtube.com/vi/jtFA_WKWBDY/0.jpg)](https://www.youtube.com/watch?v=jtFA_WKWBDY&ab_channel=%EC%9D%BD%EA%B8%B0%EC%89%AC%EC%9A%B4%EB%A7%88%EC%9D%8C)

*Click to watch the scanning and visualization workflow on YouTube*

---

## 🏗️ Use Cases

| Industry | Application |
|----------|-------------|
| **Construction** | Track site development and verify progress |
| **Architecture** | Capture real-world geometry for accurate modeling |
| **Surveying** | Quickly collect spatially accurate terrain and structure data |

<div align="center">
  <img width="506" alt="example_scan" src="https://github.com/tersite1/tersite1/assets/160453556/e14ead8f-2569-48a1-912b-5ea3b5e7bd39">
</div>

---

## 📦 PLY File Output

<p align="center">  
  <img src="https://github.com/tersite1/tersite1/assets/160453556/90472415-fae1-429b-90d2-edd2e4019085" width="32%">
  &nbsp;&nbsp;&nbsp;&nbsp;
  <img src="https://github.com/tersite1/tersite1/assets/160453556/397fc703-31ca-417a-9e95-6dd088dd1f37" width="32%">
</p>

---

## 🛠️ Build Instructions

**Requirements:**
- iPhone 12 Pro or newer with LiDAR sensor
- Xcode installed on Mac
- USB cable for device connection

**Steps:**

1. **Clone the repository:**

   ```sh
   git clone https://github.com/tersite1/DepthViz.git
   cd DepthViz
   ```

2. **Install the CocoaPods dependency (Google Mobile Ads SDK):**

   ```sh
   pod install
   ```

3. **Open the workspace in Xcode:**
   - Launch `DepthViz.xcworkspace` (not the `.xcodeproj`; `pod install` creates it).

4. **Connect your iPhone:**
   - Connect via USB cable and select it as the run destination.

5. **Build and Run:**
   - Click the "Run" button in Xcode.

**Notes:**
- All source files are already members of the `DepthViz` target — no manual "Add Files to DepthViz…" step is needed.
- The AdMob manager files are wrapped in `#if canImport(GoogleMobileAds)`, so the project also compiles before `pod install` (without ads).
- See `SETUP_INSTRUCTIONS.md` for signing, permissions and troubleshooting.
- `python3 scripts/verify_project.py` checks Xcode project membership, brace/#if balance and duplicate type names without needing a Swift toolchain.

---

## ⚙️ Technical Stack

- **Languages:** Swift, Metal, C++
- **Minimum iOS:** 18.0 (the `DepthViz` target's deployment target; the Podfile keeps the pods at 14.0)
- **Required Hardware:** LiDAR sensor (iPhone 12 Pro or newer Pro model, iPad Pro 2020 or newer)

---

## 📬 Contact & Support

For inquiries, support, or feedback:  
**Email:** minsukjang@kaist.ac.kr

---

## 👥 Contributors

**XYZ Innovation** — Dedicated to advancing LiDAR-based tools for 3D visualization and construction analytics

---

## ⚖️ License

This project is licensed under the **Creative Commons Attribution-NonCommercial-NoDerivatives 4.0 International License (CC BY-NC-ND 4.0)**.

**Terms:**
- ✅ **Allowed:** View and download for personal, non-commercial use
- ❌ **Not Allowed:** Commercial use, distribution, modification, or derivative works

See the [LICENSE](LICENSE) file for full details.

**All Rights Reserved © XYZ Innovation**

Creative Commons Attribution-NonCommercial-NoDerivatives 4.0 International

Copyright (c) 2025 XYZ Innovation

This work is licensed under the Creative Commons Attribution-NonCommercial-NoDerivatives 4.0 International License.

You are free to:
- View and download this software for personal use

Under the following terms:
- Attribution: You must give appropriate credit to XYZ Innovation
- NonCommercial: You may not use this software for commercial purposes
- NoDerivatives: You may not distribute modified versions of this software

Full license text: https://creativecommons.org/licenses/by-nc-nd/4.0/legalcode

For commercial licensing inquiries, contact: minsukjang@kaist.ac.kr
