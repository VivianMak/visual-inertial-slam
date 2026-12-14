#include <array>
#include "features/pointcloud_fusion.hpp"
#include <cstdlib>
#include <iostream>
#include <limits>

static void check(bool passed, const char* message) {
    if (!passed) { std::cerr << "FAILED: " << message << '\n'; std::exit(1); }
}
static FramePointcloud frame(std::initializer_list<std::array<float,6>> points) {
    FramePointcloud result;
    result.untransformed_frame_pointcloud.resize(6,points.size());
    Eigen::Index i=0;
    for (const auto& point : points) {
        for (int row=0; row<6; ++row) result.untransformed_frame_pointcloud(row,i)=point[row];
        ++i;
    }
    return result;
}
int main() {
    const PointCloudFusionOptions options{50,1};
    const float nan=std::numeric_limits<float>::quiet_NaN();
    auto a=frame({{0,0,1000,10,20,30},{200,0,1000,1,2,3},
                  {500,0,0,4,5,6},{nan,0,1000,7,8,9}});
    auto b=frame({{-90,0,1000,30,40,50},{900,0,1000,1,2,3}});
    b.transformation_matrix(0,3)=100;
    auto pair=mergePointClouds(a,b,options);
    check(pair.cols()==1,"discard unmatched points from both frames and invalid local depth");
    check(std::abs(pair(0,0)-5)<1e-5 && std::abs(pair(3,0)-20)<1e-5,
          "average transformed XYZ and RGB");
    auto swapped=mergePointClouds(b,a,options);
    check(swapped.isApprox(pair),"symmetric pair confirmation");
    check(mergePointClouds(a,frame({}),options).cols()==0,"empty pair contributes nothing");

    auto negative_a=frame({{-10,0,1000,10,20,30}});
    auto negative_b=frame({{-5,0,1000,30,40,50}});
    negative_a.transformation_matrix(2,3)=-2000;
    negative_b.transformation_matrix(2,3)=-2000;
    auto negative=mergePointClouds(negative_a,negative_b,options);
    check(negative.cols()==1 && negative(2,0)==-1000,
          "negative world Z remains valid when local depth was positive");
    auto invalid=frame({{0,0,0,1,2,3}});
    invalid.transformation_matrix(2,3)=1000;
    check(mergePointClouds(invalid,frame({{0,0,1000,1,2,3}}),options).cols()==0,
          "world transform cannot make undefined local depth valid");
    auto boundary=mergePointClouds(frame({{0,0,1000,1,2,3}}),
                                  frame({{50,0,1000,1,2,3}}),options);
    check(boundary.cols()==1,"inclusive distance threshold across cells");
    auto repeated=mergePointClouds(frame({{0,0,1000,1,2,3},{1,0,1000,1,2,3}}),
                                  frame({{0,0,1000,1,2,3}}),options);
    check(repeated.cols()==1,"one observation cannot confirm multiple source samples");

    ConfirmedPointCloudMap dense_seed(options);
    PointCloudMatrix seed_duplicates(6,2);
    seed_duplicates.col(0)<<0,0,1000,10,20,30;
    seed_duplicates.col(1)<<10,0,1000,30,40,50;
    dense_seed.mergeConfirmed(seed_duplicates);
    check(dense_seed.points().cols()==1 && std::abs(dense_seed.points()(0,0)-5)<1e-5,
          "first pair also suppresses nearby duplicates when seeding the map");
    ConfirmedPointCloudMap map(options);
    check(map.mergeConfirmed(pair)==1 && map.points().cols()==1,"first confirmed pair seeds map");
    PointCloudMatrix next(6,2);
    next.col(0)<<15,0,1000,40,50,60;
    next.col(1)<<10000,0,1000,40,50,60;
    check(map.mergeConfirmed(next)==2 && map.points().cols()==2,
          "update nearby global sample and add a new pair-confirmed location");
    check(std::abs(map.points()(0,0)-10)<1e-5 && map.observationWeights()[0]==4,
          "weighted pair-to-global averaging");
    next.conservativeResize(Eigen::NoChange,1);
    next.col(0)<<20,0,1000,50,60,70;
    map.mergeConfirmed(next);
    check(std::abs(map.points()(0,0)-40.0f/3)<1e-4 && map.observationWeights()[0]==6,
          "global average retains older observation weights");
    PointCloudMatrix bad=next;bad(0,0)=nan;
    const auto before=map.points();
    check(map.mergeConfirmed(bad)==0 && map.points().isApprox(before),"nonfinite incoming points rejected");
    ConfirmedPointCloudMap no_chain(options);
    PointCloudMatrix seed(6,1);seed.col(0)<<0,0,1000,1,2,3;
    no_chain.mergeConfirmed(seed);
    PointCloudMatrix chain(6,2);chain.col(0)<<40,0,1000,1,2,3;chain.col(1)<<80,0,1000,1,2,3;
    check(no_chain.mergeConfirmed(chain)==2 && std::abs(no_chain.points()(0,0)-20)<1e-5 &&
          no_chain.points().cols()==2, "confirmed new locations grow the global map");
    PointCloudMatrix duplicate_new(6,2);
    duplicate_new.col(0)<<1000,0,1000,1,2,3;
    duplicate_new.col(1)<<1020,0,1000,1,2,3;
    no_chain.mergeConfirmed(duplicate_new);
    check(no_chain.lastAddedCount()==1 && no_chain.points().cols()==3,
          "nearby incoming new samples add one averaged map point");
    std::vector<FramePointcloud> pending;
    ConfirmedPointCloudMap cycle_map(options);
    for (int call=1;call<=6;++call) {
        pending.push_back(frame({{static_cast<float>(call%2),0,1000,10,20,30}}));
        if (pending.size()==2) {
            auto confirmed=mergePointClouds(pending[0],pending[1],options);
            cycle_map.mergeConfirmed(confirmed);
            pending.clear();
        }
        check(pending.size()==static_cast<std::size_t>(call%2),
              "odd call stores one frame; even call releases both");
    }
    check(cycle_map.points().cols()==1 && cycle_map.observationWeights()[0]==6,
          "three disjoint frame pairs fuse without duplicates");
    map.clear();check(map.points().cols()==0 && map.observationWeights().empty(),"clear resets weights and map");

    bool rejected=false;
    try { mergePointClouds(a,b,PointCloudFusionOptions{0,1}); }
    catch(const std::invalid_argument&) {rejected=true;}
    check(rejected,"invalid fusion options rejected");

    // Large separated sample set exercises the spatial search rather than all-pairs distances.
    FramePointcloud grid_a,grid_b;
    grid_a.untransformed_frame_pointcloud.resize(6,10000);
    grid_b.untransformed_frame_pointcloud.resize(6,10000);
    for(int i=0;i<10000;++i){
        grid_a.untransformed_frame_pointcloud.col(i)<<20*(i%100),20*(i/100),1000,10,20,30;
        grid_b.untransformed_frame_pointcloud.col(i)=grid_a.untransformed_frame_pointcloud.col(i);
        grid_b.untransformed_frame_pointcloud(0,i)+=3;
    }
    check(mergePointClouds(grid_a,grid_b,PointCloudFusionOptions{10,1}).cols()==10000,
          "spatial matching preserves a large overlapping surface");
    std::cout << "Passed: two-frame support, weighted global fusion, unmatched rejection, depth validity, world transforms, matching boundaries, and spatial search.\n";
}
