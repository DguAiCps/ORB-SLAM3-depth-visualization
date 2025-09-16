# ORB-SLAM3 Analysis Notes

## Key Insights: RGB-D Depth vs Triangulation

### **Critical Discovery: RGB-D Does NOT Use Triangulation**

RGB-D SLAM in ORB-SLAM3 does **NOT** perform triangulation for depth computation. The system uses direct sensor depth values.

### **Current Depth Storage:**
- **`Frame::mvDepth[]`**: Direct RGB-D sensor depth (Z-component from depth map)
- **`MapPoint::mTrackDepth`**: Euclidean distance from camera to 3D point (`Pc.norm()`)
- **`FrameDrawer::vCurrentDepth`**: Copy of `mvDepth` for visualization

### **Key Findings:**

1. **RGB-D Processing (`ComputeStereoFromRGBD`)**:
   ```cpp
   const float d = imDepth.at<float>(v,u);  // Direct sensor reading
   mvDepth[i] = d;                          // Store as depth
   ```

2. **Track Depth Assignment (`Frame.cc:567`)**:
   ```cpp
   const float Pc_dist = Pc.norm();         // Euclidean distance
   pMP->mTrackDepth = Pc_dist;              // NOT triangulated depth
   ```

3. **Triangulation Methods Exist** (`GeometricTools::Triangulate`) but are used for:
   - Map initialization between keyframes
   - Multi-view geometry in local mapping
   - NOT for RGB-D depth computation

### **Implementation Need: True Depth Comparison**

To compare sensor vs triangulated depth in RGB-D mode:

1. **Must implement actual triangulation** between RGB-D frames
2. **Store triangulated depth values** separately from sensor depth
3. **Compare Z-component** of triangulated points vs sensor depth
4. **Current system cannot provide this comparison** - requires new implementation

### **Important Distinction:**
- **Sensor Depth**: Direct Z-distance from depth sensor
- **Euclidean Distance**: √(x²+y²+z²) from camera center to point
- **Triangulated Depth**: Z-component computed from stereo geometry

The comment in `FrameDrawer.cc:168` is misleading - RGB-D uses sensor depth, not triangulated depth.