#ifndef FAST_CALIB_HOLE_DETECTOR_H
#define FAST_CALIB_HOLE_DETECTOR_H

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

// Geometry-only detector: no ROS state, timestamps, or camera/extrinsic prior.
namespace fast_calib {
struct Hole {
    Eigen::Vector2d center;
    double residual = 0;
    double fitted_radius = 0;
    int sectors = 0;
    bool from_scan = false;
    bool from_background = false;
    std::vector<Eigen::Vector2d> rim;
};
struct HoleResult {
    std::vector<Hole> holes;
    std::vector<Hole> supported_candidates;
    int candidates = 0;
    double layout_error = std::numeric_limits<double>::infinity();
    std::string reason;
};

inline bool refineHole(const std::vector<Eigen::Vector2d>& samples,
                       Eigen::Vector2d center, double radius, Hole& out, int min_support=16, int min_sectors=12) {
    if (samples.size() < size_t(min_support) || radius <= 0) return false;
    // Equal weight per angular bin prevents dense scan lines / repeated frames
    // from pulling the center toward a small, heavily sampled arc.
    const int bins = 24;
    double fitted_radius=radius;
    for (int iteration = 0; iteration < 20; ++iteration) {
        std::array<int, bins> counts{};
        for (const auto& p : samples) {
            auto d = p - center;
            int b = std::min(bins-1, int((std::atan2(d.y(),d.x()) + M_PI) * bins / (2*M_PI)));
            ++counts[b];
        }
        Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
        Eigen::Vector3d g = Eigen::Vector3d::Zero();
        for (const auto& p : samples) {
            Eigen::Vector2d d = center - p;
            double n = d.norm();
            if (n < 1e-8) continue;
            int b = std::min(bins-1, int((std::atan2(-d.y(),-d.x()) + M_PI) * bins / (2*M_PI)));
            double e = n - fitted_radius;
            double w = std::min(1.0, 0.008 / std::max(std::abs(e),1e-9)) / counts[b];
            Eigen::Vector3d J(d.x()/n,d.y()/n,-1);
            H += w * J * J.transpose(); g += w * J * e;
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(H);
        if (eig.info() != Eigen::Success || eig.eigenvalues()[0] < 0.05) return false;
        Eigen::Vector3d step = H.ldlt().solve(g);
        if (!step.allFinite() || step.norm() > radius) return false;
        center -= step.head<2>();
        fitted_radius -= step.z();
        if (step.norm() < 1e-5) break;
    }
    // Last usable board returns can lie outside the physical aperture due to
    // finite beam spacing and mixed edge returns rejected by plane fitting.
    // Treat that common radial offset as a nuisance parameter; never force it
    // into the center. Keep a tight physical radius bound and full layout test.
    if(fitted_radius<radius-.012 || fitted_radius>radius+std::min(.035,.3*radius)) return false;
    std::array<bool, bins> covered{};
    double sum = 0;
    out.rim.clear();
    for (const auto& p : samples) {
        Eigen::Vector2d d = p-center;
        double e = std::abs(d.norm()-fitted_radius);
        if (e > 0.02) continue;
        int b = std::min(bins-1, int((std::atan2(d.y(),d.x())+M_PI)*bins/(2*M_PI)));
        covered[b] = true; sum += e*e; out.rim.push_back(p);
    }
    int coverage = std::count(covered.begin(),covered.end(),true);
    int longest = 0, run = 0;
    for (int i=0;i<2*bins;++i) { run = covered[i%bins] ? 0 : run+1; longest=std::max(longest,run); }
    // A short circular arc is not sufficient evidence of a hole center.
    if (out.rim.size()<size_t(min_support) || coverage<min_sectors || longest>=bins/2) return false;
    out.residual=std::sqrt(sum/out.rim.size());
    if (out.residual>0.012) return false;
    out.center=center; out.sectors=coverage; out.fitted_radius=fitted_radius;
    return true;
}

// Known-radius voting on scan discontinuities does not require a sealed hole
// in the occupancy raster. Both possible centers of each chord vote; support,
// empty interior and rectangle checks eliminate the wrong side of the chord.
inline std::vector<Hole> scanHoleCandidates(const std::vector<Eigen::Vector2d>& edges,
                                            double radius, Eigen::Vector2d lo,
                                            int W, int H, double res) {
    std::vector<Hole> result;
    if(edges.size()<8) return result;
    std::vector<Eigen::Vector2d> points;
    cv::Mat used=cv::Mat::zeros(H,W,CV_8U);
    for(const auto& p:edges) {
        int x=int((p.x()-lo.x())/res),y=int((p.y()-lo.y())/res);
        if(x<0||x>=W||y<0||y>=H||used.at<unsigned char>(y,x)) continue;
        used.at<unsigned char>(y,x)=1;points.push_back(p);
    }
    if(points.size()>2000) {
        std::vector<Eigen::Vector2d> sampled;
        for(size_t i=0;i<2000;++i) sampled.push_back(points[i*points.size()/2000]);
        points.swap(sampled);
    }
    cv::Mat votes=cv::Mat::zeros(H,W,CV_32F);
    for(size_t i=0;i<points.size();++i) for(size_t j=i+1;j<points.size();++j) {
        Eigen::Vector2d d=points[j]-points[i];double length=d.norm();
        if(length<radius*.4 || length>2*radius) continue;
        Eigen::Vector2d mid=(points[i]+points[j])*.5;
        Eigen::Vector2d perp(-d.y()/length,d.x()/length);
        double h=std::sqrt(std::max(0.0,radius*radius-length*length*.25));
        for(double sign:{-1.,1.}) {
            Eigen::Vector2d center=mid+sign*h*perp;
            int x=int((center.x()-lo.x())/res),y=int((center.y()-lo.y())/res);
            if(x>=0&&x<W&&y>=0&&y<H) votes.at<float>(y,x)+=1;
        }
    }
    cv::Mat smooth;
    cv::boxFilter(votes,smooth,-1,cv::Size(3,3),cv::Point(-1,-1),false);
    for(int attempt=0;attempt<60;++attempt) {
        double score;cv::Point peak;cv::minMaxLoc(smooth,nullptr,&score,nullptr,&peak);
        if(score<5) break;
        Eigen::Vector2d seed=lo+res*Eigen::Vector2d(peak.x+.5,peak.y+.5);
        cv::circle(smooth,peak,std::max(1,int(radius*.4/res)),cv::Scalar(0),-1);
        std::vector<Eigen::Vector2d> rim;
        for(const auto& p:points) if(std::abs((p-seed).norm()-radius)<.025) rim.push_back(p);
        Hole hole;
        if(!refineHole(rim,seed,radius,hole,8,8)) continue;
        hole.from_scan=true;
        bool duplicate=false;
        for(auto& c:result) if((c.center-hole.center).norm()<radius*.5) {
            if(hole.residual<c.residual) c=hole;
            duplicate=true;break;
        }
        if(!duplicate) result.push_back(hole);
    }
    return result;
}

inline double holeQuality(const Hole& h) {
    return h.residual+.0008*(24-h.sectors);
}

inline void mergeHoleCandidate(std::vector<Hole>& candidates,const Hole& hole,double radius) {
    // Preserve distinct measured estimates of the same aperture until layout
    // scoring. Prematurely choosing the smallest circle residual can retain a
    // center biased by a partial arc and discard the correct alternative.
    for(auto& c:candidates) if((c.center-hole.center).norm()<std::min(.015,radius*.15)) {
        if(holeQuality(hole)<holeQuality(c)) c=hole;
        return;
    }
    candidates.push_back(hole);
}

inline bool fitPlaneHole(const std::vector<Eigen::Vector2d>& unique,
                         const Eigen::Vector2d& seed,double radius,Hole& hole,int min_sectors=12) {
    std::array<double,72> nearest;nearest.fill(std::numeric_limits<double>::infinity());
    std::array<Eigen::Vector2d,72> rim_points;
    for(const auto& p:unique) {
        Eigen::Vector2d d=p-seed;double r=d.norm();
        if(r<radius*.60||r>radius+.045) continue;
        int b=std::min(71,int((std::atan2(d.y(),d.x())+M_PI)*72/(2*M_PI)));
        if(r<nearest[b]) {nearest[b]=r;rim_points[b]=p;}
    }
    std::vector<Eigen::Vector2d> rim;
    for(int b=0;b<72;++b) if(std::isfinite(nearest[b])) rim.push_back(rim_points[b]);
    if(!refineHole(rim,seed,radius,hole,16,min_sectors) || (hole.center-seed).norm()>.06) return false;
    int inside=0,outside=0;
    for(const auto& p:unique) {
        double r=(p-hole.center).norm();
        if(r<radius*.7) ++inside;
        if(r>radius+.01&&r<radius+.05) ++outside;
    }
    double density_in=inside/(M_PI*std::pow(radius*.7,2));
    double density_out=outside/(M_PI*(std::pow(radius+.05,2)-std::pow(radius+.01,2)));
    return outside>=16&&density_in<=.25*density_out;
}

// Rays returning behind the board passed through an aperture or outside its
// silhouette. Their intersections with the board plane are measured free-space
// evidence, complementary to the last (outside) board returns.
inline std::vector<Hole> backgroundHoleCandidates(
        const cv::Mat& occupied,const std::vector<Eigen::Vector2d>& rays,
        Eigen::Vector2d lo,double res,double radius) {
    std::vector<Hole> result;
    if(rays.size()<16) return result;
    cv::Mat blocked,empty=cv::Mat::zeros(occupied.size(),CV_8U);
    cv::dilate(occupied,blocked,cv::getStructuringElement(cv::MORPH_ELLIPSE,cv::Size(3,3)));
    std::vector<Eigen::Vector2d> unique;
    for(const auto& p:rays) {
        int x=int((p.x()-lo.x())/res),y=int((p.y()-lo.y())/res);
        if(x<0||x>=empty.cols||y<0||y>=empty.rows||blocked.at<unsigned char>(y,x)||empty.at<unsigned char>(y,x)) continue;
        empty.at<unsigned char>(y,x)=255;unique.push_back(p);
    }
    for(int gap:{1,2,4,6,8}) {
        cv::Mat closed;
        cv::morphologyEx(empty,closed,cv::MORPH_CLOSE,
            cv::getStructuringElement(cv::MORPH_ELLIPSE,cv::Size(2*gap+1,2*gap+1)));
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(closed,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
        for(const auto& contour:contours) {
            std::vector<cv::Point> hull;cv::convexHull(contour,hull);
            double area=cv::contourArea(hull)*res*res;
            cv::Rect box=cv::boundingRect(hull);
            if(area<.2*M_PI*radius*radius||area>1.6*M_PI*radius*radius||
               std::max(box.width,box.height)*res>2*radius+.07) continue;
            auto m=cv::moments(hull);if(m.m00<=0) continue;
            Eigen::Vector2d seed=lo+res*Eigen::Vector2d(m.m10/m.m00,m.m01/m.m00);
            std::array<double,36> furthest{};
            std::array<Eigen::Vector2d,36> rim_points;
            for(const auto& p:unique) {
                Eigen::Vector2d d=p-seed;double r=d.norm();
                if(r<radius*.5||r>radius+.025) continue;
                cv::Point2f pixel((p.x()-lo.x())/res,(p.y()-lo.y())/res);
                if(cv::pointPolygonTest(hull,pixel,false)<0) continue;
                int b=std::min(35,int((std::atan2(d.y(),d.x())+M_PI)*36/(2*M_PI)));
                if(r>furthest[b]) {furthest[b]=r;rim_points[b]=p;}
            }
            std::vector<Eigen::Vector2d> rim;
            for(int i=0;i<36;++i) if(furthest[i]>0) rim.push_back(rim_points[i]);
            Hole hole;
            if(!refineHole(rim,seed,radius-.01,hole,12,12)||
               hole.fitted_radius>radius+.015) continue;
            int free_inside=0,occupied_inside=0,occupied_outside=0;
            std::array<bool,24> outside_sectors{};
            for(const auto& p:unique) if((p-hole.center).norm()<radius*.7) ++free_inside;
            const double outer=radius+.05;
            for(int y=std::max(0,int((hole.center.y()-outer-lo.y())/res));
                y<std::min(occupied.rows,int((hole.center.y()+outer-lo.y())/res)+1);++y)
            for(int x=std::max(0,int((hole.center.x()-outer-lo.x())/res));
                x<std::min(occupied.cols,int((hole.center.x()+outer-lo.x())/res)+1);++x) {
                if(!occupied.at<unsigned char>(y,x)) continue;
                Eigen::Vector2d p=lo+res*Eigen::Vector2d(x+.5,y+.5);
                Eigen::Vector2d delta=p-hole.center;double distance=delta.norm();
                if(distance<radius*.7) ++occupied_inside;
                if(distance>radius+.01&&distance<outer) {
                    ++occupied_outside;
                    int b=std::min(23,int((std::atan2(delta.y(),delta.x())+M_PI)*24/(2*M_PI)));
                    outside_sectors[b]=true;
                }
            }
            if(free_inside<12||free_inside<3*occupied_inside||occupied_outside<16||
               std::count(outside_sectors.begin(),outside_sectors.end(),true)<8) continue;
            hole.from_background=true;
            mergeHoleCandidate(result,hole,radius);
        }
    }
    return result;
}

inline HoleResult detectHoles(const std::vector<Eigen::Vector2d>& points,
                              double radius, double width, double height,
                              const std::vector<Eigen::Vector2d>& scan_edges = {},
                              const std::vector<Eigen::Vector2d>& background_rays = {}) {
    HoleResult result;
    if (points.empty() || !std::isfinite(radius) || !std::isfinite(width) ||
        !std::isfinite(height) || radius<=0 || width<=2*radius || height<=2*radius) {
        result.reason="empty plane or invalid target dimensions"; return result;
    }
    Eigen::Vector2d lo=points.front(), hi=lo;
    for (const auto& p:points) { if(!p.allFinite()) continue; lo=lo.cwiseMin(p); hi=hi.cwiseMax(p); }
    const double res=0.005; // Candidate raster only; original cloud is retained.
    lo.array()-=0.08; hi.array()+=0.08;
    if (!lo.allFinite() || !hi.allFinite() || (hi-lo).maxCoeff()>12) {
        result.reason="plane extent too large; tighten distance filter"; return result;
    }
    int W=int((hi.x()-lo.x())/res)+1, H=int((hi.y()-lo.y())/res)+1;
    if (static_cast<double>(W)*H>4000000) { result.reason="plane raster too large"; return result; }
    cv::Mat occupied=cv::Mat::zeros(H,W,CV_8U);
    std::vector<Eigen::Vector2d> sums(W*H,Eigen::Vector2d::Zero());
    std::vector<int> counts(W*H,0);
    for (const auto& p:points) {
        if(!p.allFinite()) continue;
        int x=int((p.x()-lo.x())/res), y=int((p.y()-lo.y())/res);
        if(x<0||x>=W||y<0||y>=H) continue;
        occupied.at<unsigned char>(y,x)=255; sums[y*W+x]+=p; ++counts[y*W+x];
    }
    std::vector<Eigen::Vector2d> unique;
    for(int i=0;i<W*H;++i) if(counts[i]) unique.push_back(sums[i]/counts[i]);
    std::vector<Hole> candidates;
    for(const auto& hole:backgroundHoleCandidates(occupied,background_rays,lo,res,radius))
        mergeHoleCandidate(candidates,hole,radius);
    for(const auto& hole:scanHoleCandidates(scan_edges,radius,lo,W,H,res)) {
        int inside=0,outside=0;
        for(const auto& p:unique) {
            double r=(p-hole.center).norm();
            if(r<radius*.7) ++inside;
            if(r>radius+.01 && r<radius+.05) ++outside;
        }
        double inside_area=M_PI*std::pow(radius*.7,2);
        double outside_area=M_PI*(std::pow(radius+.05,2)-std::pow(radius+.01,2));
        if(outside>=16 && inside/inside_area<=.25*outside/outside_area)
            mergeHoleCandidate(candidates,hole,radius);
    }
    // Small-to-large closing generates seeds only. Fit/validation always use
    // unclosed cells, so morphology cannot fabricate circular support.
    for(int gap:{1,2,4,6,8,10,12}) {
        if(gap*res>radius*0.55) continue;
        cv::Mat closed;
        cv::morphologyEx(occupied,closed,cv::MORPH_CLOSE,
                        cv::getStructuringElement(cv::MORPH_ELLIPSE,cv::Size(2*gap+1,2*gap+1)));
        std::vector<std::vector<cv::Point>> contours;
        std::vector<cv::Vec4i> hierarchy;
        cv::findContours(closed,contours,hierarchy,cv::RETR_CCOMP,cv::CHAIN_APPROX_SIMPLE);
        for(size_t i=0;i<contours.size();++i) {
            if(hierarchy[i][3]<0) continue;
            double area=cv::contourArea(contours[i])*res*res;
            if(area<0.25*M_PI*radius*radius || area>1.8*M_PI*radius*radius) continue;
            auto m=cv::moments(contours[i]); if(m.m00<=0) continue;
            Eigen::Vector2d seed=lo+res*Eigen::Vector2d(m.m10/m.m00,m.m01/m.m00);
            Hole hole;
            if(fitPlaneHole(unique,seed,radius,hole)) mergeHoleCandidate(candidates,hole,radius);
        }
    }
    // Sparse concentric scans need not form a sealed raster contour. Use
    // measured hole pairs to propose additional search locations. Each proposal
    // must independently fit actual boundary samples and have an empty interior;
    // the known layout never supplies an output center or a missing observation.
    auto anchors=candidates;
    std::sort(anchors.begin(),anchors.end(),[](const Hole& a,const Hole& b){return holeQuality(a)<holeQuality(b);});
    if(anchors.size()>12) anchors.resize(12);
    std::vector<Eigen::Vector2d> tried;
    auto propose=[&](const Eigen::Vector2d& seed) {
        if((seed.array()<lo.array()+radius).any() || (seed.array()>hi.array()-radius).any()) return;
        for(const auto& p:tried) if((p-seed).norm()<.025) return;
        tried.push_back(seed);
        Hole hole;
        if(fitPlaneHole(unique,seed,radius,hole,10)) mergeHoleCandidate(candidates,hole,radius);
    };
    for(size_t a=0;a<anchors.size();++a) for(size_t b=a+1;b<anchors.size();++b) {
        Eigen::Vector2d delta=anchors[b].center-anchors[a].center;
        double distance=delta.norm();if(distance<1e-6) continue;
        Eigen::Vector2d u=delta/distance,v(-u.y(),u.x());
        for(int swap=0;swap<2;++swap) {
            double along=swap?height:width,across=swap?width:height;
            if(std::abs(distance-along)>.05) continue;
            Eigen::Vector2d base=(anchors[a].center+anchors[b].center)*.5-u*along*.5;
            for(double sign:{-1.,1.}) {
                propose(base);propose(base+u*along);
                propose(base+v*(sign*across));propose(base+u*along+v*(sign*across));
            }
        }
        double diagonal=std::hypot(width,height);
        if(std::abs(distance-diagonal)<=.05) {
            Eigen::Vector2d base=(anchors[a].center+anchors[b].center)*.5-u*diagonal*.5;
            propose(base);propose(base+u*diagonal);
            for(double sign:{-1.,1.}) {
                propose(base+u*(width*width/diagonal)+v*(sign*width*height/diagonal));
                propose(base+u*(height*height/diagonal)-v*(sign*width*height/diagonal));
            }
        }
    }
    result.candidates=int(candidates.size());
    std::sort(candidates.begin(),candidates.end(),[](const Hole& a,const Hole& b){return holeQuality(a)<holeQuality(b);});
    if(candidates.size()>24) candidates.resize(24);
    result.supported_candidates=candidates;
    const int N=int(candidates.size());
    std::array<double,6> expected{{width,width,height,height,std::hypot(width,height),std::hypot(width,height)}};
    std::sort(expected.begin(),expected.end());
    double best=std::numeric_limits<double>::infinity();
    std::vector<std::pair<double,std::array<int,4>>> layouts;
    // Validate every subset, including exactly four candidates. Never invent a
    // missing center or snap measured centers onto an ideal rectangle.
    for(int a=0;a<N;++a) for(int b=a+1;b<N;++b)
    for(int c=b+1;c<N;++c) for(int d=c+1;d<N;++d) {
        int ids[4]={a,b,c,d}; std::array<double,6> distances;
        int k=0; for(int u=0;u<4;++u) for(int v=u+1;v<4;++v)
            distances[k++]=(candidates[ids[u]].center-candidates[ids[v]].center).norm();
        std::sort(distances.begin(),distances.end());
        double worst=0, squared=0, quality=0;
        for(int j=0;j<6;++j) { double e=std::abs(distances[j]-expected[j]); worst=std::max(worst,e); squared+=e*e; }
        result.layout_error=std::min(result.layout_error,worst);
        if(worst>0.035) continue;
        for(int id:ids) quality+=holeQuality(candidates[id]);
        double score=std::sqrt(squared/6)+quality/4;
        layouts.push_back({score,{{a,b,c,d}}});
        if(score<best) {
            best=score; result.holes.clear();
            for(int id:ids) result.holes.push_back(candidates[id]);
        }
    }
    if(std::isfinite(best)) for(const auto& layout:layouts) {
        if(layout.first-best>=.004) continue;
        bool same_board=true;
        for(int id:layout.second) {
            double distance=std::numeric_limits<double>::infinity();
            for(const auto& h:result.holes) distance=std::min(distance,(candidates[id].center-h.center).norm());
            if(distance>radius*.5) {same_board=false;break;}
        }
        if(!same_board) {
            result.holes.clear(); result.reason="ambiguous four-hole layouts"; return result;
        }
    }
    result.reason=result.holes.empty() ? (N<4 ? "insufficient well-supported holes" : "four-hole layout mismatch") : "ok";
    return result;
}
} // namespace fast_calib
#endif
