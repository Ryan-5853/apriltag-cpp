#include "arm_control.hpp"
#include <cmath>
#include <numeric>
#include <unordered_map>

namespace apt {
namespace {
constexpr double Pi = 3.14159265358979323846;
constexpr double Epsilon = 1e-7;
using Point2 = cv::Vec2d;
using Quaternion = cv::Vec4d;

template<int N> cv::Vec<double,N> vector(const json& value) {
    auto values = value.get<std::array<double,N>>();
    for (double item : values)
        if (!std::isfinite(item)) throw std::runtime_error("反向表包含非有限数值");
    return cv::Vec<double,N>(values.data());
}

json array(ArmPoint value) { return {value[0],value[1],value[2]}; }

ArmPoint rotate(Quaternion q, ArmPoint v) {
    const ArmPoint axis{q[0],q[1],q[2]};
    const ArmPoint cross = 2 * axis.cross(v);
    return v + q[3] * cross + axis.cross(cross);
}

// Each node bounds a subset of calibrated Delaunay simplices. Barycentric
// transforms and the original simplex ordering are compiled during import.
template<int N> class Mesh {
    using V = cv::Vec<double,N>;
    using Ticks = std::array<int,N>;
    struct Cell {
        std::array<int,N+1> ids;
        std::array<V,N+1> transform;
        V lower,upper;
    };
    struct Node { V lower,upper; int first,last,left=-1,right=-1; };
    V lower_,scale_;
    std::vector<V> points_;
    std::vector<Ticks> ticks_;
    std::map<Ticks,size_t> exact_;
    std::vector<Quaternion> rotations_;
    std::vector<Cell> cells_;
    std::vector<int> order_;
    std::vector<Node> nodes_;

    int build(int first, int last) {
        Node node{cells_[order_[first]].lower,cells_[order_[first]].upper,first,last};
        for (int i=first+1; i<last; ++i) {
            const auto& cell=cells_[order_[i]];
            for (int a=0; a<N; ++a) {
                node.lower[a]=std::min(node.lower[a],cell.lower[a]);
                node.upper[a]=std::max(node.upper[a],cell.upper[a]);
            }
        }
        const int id=static_cast<int>(nodes_.size());
        nodes_.push_back(node);
        if (last-first<=8) return id;
        int axis=0;
        auto extent=node.upper-node.lower;
        for (int a=1; a<N; ++a) if (extent[a]>extent[axis]) axis=a;
        const int middle=(first+last)/2;
        std::nth_element(order_.begin()+first,order_.begin()+middle,order_.begin()+last,
            [&](int a,int b){return cells_[a].lower[axis]+cells_[a].upper[axis]
                                   <cells_[b].lower[axis]+cells_[b].upper[axis];});
        const int left=build(first,middle),right=build(middle,last);
        nodes_[id].left=left;
        nodes_[id].right=right;
        return id;
    }

    static bool inside(V point,V lower,V upper) {
        for (int i=0;i<N;++i)
            if (point[i]<lower[i]-1e-10 || point[i]>upper[i]+1e-10) return false;
        return true;
    }

    void search(int id,V point,int& best,std::array<double,N+1>& weights) const {
        const auto& node=nodes_[id];
        if (!inside(point,node.lower,node.upper)) return;
        if (node.left>=0) {
            search(node.left,point,best,weights);
            search(node.right,point,best,weights);
            return;
        }
        for (int i=node.first;i<node.last;++i) {
            const int index=order_[i];
            if (index>=best) continue;
            const auto& cell=cells_[index];
            if (!inside(point,cell.lower,cell.upper)) continue;
            const auto delta=point-cell.transform[N];
            std::array<double,N+1> next{};
            next[N]=1.;
            for (int a=0;a<N;++a) {
                next[a]=cell.transform[a].dot(delta);
                next[N]-=next[a];
            }
            if (std::any_of(next.begin(),next.end(),[](double w){return w<-3e-14||w>1.+3e-14;}))
                continue;
            best=index;
            weights=next;
        }
    }
public:
    std::vector<ArmPoint> positions;
    explicit Mesh(const json& input) {
        if (input.is_null()) return;
        lower_=vector<N>(input.at("lower"));scale_=vector<N>(input.at("scale"));
        ticks_=input.at("ticks").get<std::vector<Ticks>>();
        if (ticks_.size()>5500 || input.at("simplices").size()>160000)
            throw std::runtime_error("姿态查表网格过大");
        for (const auto& q:input.at("quaternions")) rotations_.push_back(vector<4>(q));
        for (const auto& p:input.at("positions")) positions.push_back(vector<3>(p));
        if (rotations_.size()!=ticks_.size() || positions.size()!=ticks_.size())
            throw std::runtime_error("姿态查表数据不完整");
        for (int d=0;d<N;++d) if (scale_[d]<=0) throw std::runtime_error("姿态查表比例无效");
        for(size_t i=0;i<ticks_.size();++i) exact_.emplace(ticks_[i],i);
        for (auto ticks:ticks_) {
            V p;
            for (int i=0;i<N;++i) p[i]=(ticks[i]-lower_[i])/scale_[i];
            points_.push_back(p);
        }
        for (const auto& row:input.at("simplices")) {
            Cell cell;
            cell.ids=row.at("indices").get<std::array<int,N+1>>();
            cell.lower=cell.upper=points_.at(cell.ids[0]);
            for (int i=0;i<=N;++i) {
                auto point=points_.at(cell.ids[i]);
                for (int a=0;a<N;++a) {
                    cell.lower[a]=std::min(cell.lower[a],point[a]);
                    cell.upper[a]=std::max(cell.upper[a],point[a]);
                }
                cell.transform[i]=vector<N>(row.at("transform").at(i));
            }
            cells_.push_back(cell);
        }
        order_.resize(cells_.size());
        std::iota(order_.begin(),order_.end(),0);
        if (!order_.empty()) build(0,static_cast<int>(order_.size()));
    }

    int yawTick(size_t index) const {return ticks_.at(index)[0];}
    Quaternion at(size_t index) const { return rotations_[index]; }

    std::optional<Quaternion> lookup(Ticks ticks) const {
        auto exact=exact_.find(ticks);
        if (exact!=exact_.end()) return rotations_[exact->second];
        if (nodes_.empty()) return {};
        V point;
        for (int i=0;i<N;++i) point[i]=(ticks[i]-lower_[i])/scale_[i];
        int best=static_cast<int>(cells_.size());
        std::array<double,N+1> weights{};
        search(0,point,best,weights);
        if (best==static_cast<int>(cells_.size())) return {};
        const auto& cell=cells_[best];
        const auto reference=rotations_[cell.ids[std::max_element(weights.begin(),weights.end())-weights.begin()]];
        Quaternion q{};
        for (int i=0;i<=N;++i) {
            const auto& current=rotations_[cell.ids[i]];
            q += current * std::clamp(weights[i],0.,1.) * (current.dot(reference)<0 ? -1. : 1.);
        }
        return q/cv::norm(q);
    }
};

struct Solution { std::array<int,4> ticks; double yaw; };
}

struct ArmLookup::Data {
    json meta,servo,correction;
    ArmPoint origin,center,tag_offset;
    cv::Matx33d rotation,axes;
    Point2 pivot,tangent,reference_uv,low;
    std::array<Point2,2> basis;
    double vertical,standoff,base_yaw,spacing;
    int home;
    std::array<int,2> fixed,shape;
    std::optional<std::array<int,4>> home_ticks;
    std::optional<int> gripper_close, gripper_open;
    std::optional<ArmLevelModel> level_model;
    std::vector<double> angles,offsets,along,heights;
    std::vector<cv::Vec4d> yaw_coefficients;
    std::vector<std::vector<ArmPoint>> parts;
    std::vector<ArmPoint> grid;
    std::map<std::array<int64_t,2>,std::array<int,3>> anchors;
    Mesh<4> full;
    Mesh<3> planar;
    std::vector<ArmPoint> measured_offsets,tag_positions;
    struct Orbit {double radius,phase,height;size_t index;};
    std::vector<Orbit> orbits;

    explicit Data(const json& j)
        : meta(j.at("workspace")),servo(j.at("servo")),correction(j.at("correction")),
          origin(vector<3>(j.at("origin"))),center(vector<3>(j.at("center"))),tag_offset(vector<3>(j.at("tag_offset"))),
          pivot(vector<2>(j.at("pivot"))),tangent(vector<2>(j.at("tangent"))),reference_uv(vector<2>(j.at("reference_uv"))),
          low(vector<2>(j.at("plane").at("low"))),vertical(j.at("vertical_scale")),standoff(j.at("aircraft_offset_mm")),
          base_yaw(j.at("base_yaw")),spacing(j.at("plane").at("spacing")),home(j.at("default_yaw")),
          fixed(j.at("fixed_ticks")),shape(j.at("plane").at("shape")),full(j.at("mesh")),planar(j.at("base_mesh")) {
        if (j.at("version")!=1 || servo.size()!=6 || std::abs(vertical)<.5 || spacing<=0. ||
            shape[0]<2 || shape[0]>4000 || shape[1]<2 || shape[1]>4000 ||
            shape[0]*shape[1]>120000 || !std::isfinite(standoff) || standoff<=0.)
            throw std::runtime_error("机械臂反向表格式不受支持");
        const auto valid_gripper_target=[&](const json& target) {
            return target.is_number_integer() && target>=0 && target<=4095 &&
                target>=servo.at(5).at("min_ticks") && target<=servo.at(5).at("max_ticks");
        };
        if (j.contains("gripper_close_ticks")) {
            const auto& target=j.at("gripper_close_ticks");
            if (!valid_gripper_target(target)) throw std::runtime_error("夹爪收紧位置超出舵机行程");
            gripper_close=target.get<int>();
        }
        if (j.contains("gripper_open_ticks")) {
            const auto& target=j.at("gripper_open_ticks");
            if (!valid_gripper_target(target) || (gripper_close && target==*gripper_close))
                throw std::runtime_error("夹爪松开位置无效");
            gripper_open=target.get<int>();
        } else if (valid_gripper_target(fixed[1]) && gripper_close!=fixed[1]) {
            gripper_open=fixed[1];
        }
        if (j.contains("home_ticks")) {
            const auto& origin_ticks=j.at("home_ticks");
            if (!origin_ticks.is_array() || origin_ticks.size()!=4 || origin_ticks[0]!=home)
                throw std::runtime_error("机械臂原点格式无效");
            for (size_t i=0;i<5;++i) {
                const auto& target=i<4?origin_ticks[i]:json(fixed[0]);
                const auto& axis=servo.at(i);
                const auto& limits=axis.at("calibrated_limits");
                if (!target.is_number_integer() || target<0 || target>4095 ||
                    target<axis.at("min_ticks") || target>axis.at("max_ticks") ||
                    target<limits.at(0) || target>limits.at(1))
                    throw std::runtime_error("机械臂原点超出 ID "+std::to_string(i+1)+" 的标定行程");
            }
            home_ticks=origin_ticks.get<std::array<int,4>>();
        }
        if (j.contains("level_model")&&!j.at("level_model").is_null()) {
            const auto& source=j.at("level_model");
            const auto signs=source.at("signs").get<std::array<int,2>>();
            const auto& wrist=source.at("wrist_zero_ticks");
            const double gain=source.at("degrees_per_tick"),rms=source.at("rms_deg");
            if (!home_ticks||(signs[0]!=-1&&signs[0]!=1)||(signs[1]!=-1&&signs[1]!=1)||
                !wrist.is_number_integer()||wrist<0||wrist>4095||
                wrist<servo.at(3).at("calibrated_limits").at(0)||wrist>servo.at(3).at("calibrated_limits").at(1)||
                !std::isfinite(gain)||gain<.055||gain>.14||!std::isfinite(rms)||rms<0||rms>3.)
                throw std::runtime_error("末端水平关节模型无效");
            level_model=ArmLevelModel{signs,{(*home_ticks)[1],(*home_ticks)[2]},wrist.get<int>(),gain,rms};
        }
        for (int i=0;i<3;++i) {
            auto r=vector<3>(j.at("rotation").at(i));
            auto a=vector<3>(j.at("viewer_axes").at(i));
            for (int d=0;d<3;++d) {rotation(i,d)=r[d];axes(i,d)=a[d];}
        }
        for (int i=0;i<2;++i) basis[i]=vector<2>(j.at("base_to_planar").at(i));
        const auto& yaw=j.at("yaw");
        angles=yaw.at("angles").get<std::vector<double>>();
        offsets=yaw.at("offsets").get<std::vector<double>>();
        along=yaw.at("along").get<std::vector<double>>();
        heights=yaw.at("heights").get<std::vector<double>>();
        for (const auto& row:yaw.at("coefficients")) yaw_coefficients.push_back(vector<4>(row));
        if (angles.size()<2 || angles.size()>64 || offsets.size()!=angles.size() ||
            along.size()!=angles.size() || heights.size()!=angles.size() || yaw_coefficients.size()+1!=angles.size()
            || std::adjacent_find(angles.begin(),angles.end(),std::greater_equal<double>())!=angles.end())
            throw std::runtime_error("yaw 切片无效");
        const auto& plane=j.at("plane");
        for (const auto& part:plane.at("parts")) {
            auto& rows=parts.emplace_back();
            for (const auto& row:part) rows.push_back(vector<3>(row));
            if (rows.empty()) throw std::runtime_error("可查范围为空");
        }
        for (const auto& row:plane.at("grid")) grid.push_back(vector<3>(row));
        if (grid.size()!=static_cast<size_t>(shape[0]*shape[1])) throw std::runtime_error("平面反查网格不完整");
        for (const auto& row:plane.at("anchors")) {
            const auto uv=vector<2>({row.at(0),row.at(1)});
            anchors[key(uv)]={row.at(2).get<int>(),row.at(3).get<int>(),row.at(4).get<int>()};
        }
        for (size_t i=0;i<full.positions.size();++i) {
            measured_offsets.push_back(rotate(full.at(i),tag_offset));
            tag_positions.push_back(full.positions[i]+measured_offsets.back());
            // The dense planar samples share the home yaw. Sweep them
            // continuously instead of snapping between measured slices.
            if (std::abs(full.yawTick(i)-home)>15) continue;
            const auto p=tag_positions.back();
            const double x=p[0]-pivot[0],y=p[1]-pivot[1];
            orbits.push_back({std::hypot(x,y),std::atan2(y,x)-base_yaw*Pi/180.,p[2],i});
        }
        order.resize(tag_positions.size());
        std::iota(order.begin(),order.end(),0);
        buildTags(0,order.size(),0);
        std::vector<size_t> ids(parts.size());
        std::iota(ids.begin(),ids.end(),0);
        split({-extent,-extent},{extent,extent},std::move(ids),10);
        meta["name"]=j.at("name");meta["model_frame"]=j.at("model_frame");
        meta["center_camera_mm"]=array(center);meta["aircraft_offset_mm"]=standoff;
    }

    static std::array<int64_t,2> key(Point2 xy) {
        return {static_cast<int64_t>(std::nearbyint(xy[0]*1e8)),static_cast<int64_t>(std::nearbyint(xy[1]*1e8))};
    }

    // Exclude a part only when a whole box fails one of its half-spaces.
    // Leaves still apply the original point test, including its tolerance.
    struct Region {
        Point2 mid;
        std::array<size_t,4> child{};
        std::vector<size_t> ids;
    };
    std::vector<Region> regions;
    static constexpr double extent=2048.;
    size_t split(Point2 lo,Point2 hi,std::vector<size_t> ids,int depth) {
        const auto id=regions.size();
        regions.emplace_back();
        if(ids.size()<=10||depth==0||regions.size()>32000) {
            regions[id].ids=std::move(ids);
            return id;
        }
        const auto mid=regions[id].mid=(lo+hi)*.5;
        for(int k=0;k<4;++k) {
            Point2 a{k&1?mid[0]:lo[0],k&2?mid[1]:lo[1]};
            Point2 b{k&1?hi[0]:mid[0],k&2?hi[1]:mid[1]};
            std::vector<size_t> keep;
            for(auto i:ids) {
                bool possible=true;
                for(auto f:parts[i]) {
                    if(f.dot({f[0]<0?b[0]:a[0],f[1]<0?b[1]:a[1],1})>1.01e-8) {
                        possible=false;
                        break;
                    }
                }
                if(possible) keep.push_back(i);
            }
            const auto child=split(a,b,std::move(keep),depth-1);
            regions[id].child[k]=child;
        }
        return id;
    }

    std::vector<size_t> order;
    using Ranks=std::array<std::pair<double,size_t>,3>;
    void buildTags(size_t begin,size_t end,int axis) {
        if(begin==end) return;
        auto mid=(begin+end)/2;
        std::nth_element(order.begin()+begin,order.begin()+mid,order.begin()+end,
            [&](size_t i,size_t j){return tag_positions[i][axis]<tag_positions[j][axis];});
        buildTags(begin,mid,(axis+1)%3);
        buildTags(mid+1,end,(axis+1)%3);
    }
    void closest(ArmPoint point,Ranks& ranks,size_t begin,size_t end,int axis) const {
        if(begin==end) return;
        const auto mid=(begin+end)/2,i=order[mid];
        const auto delta=tag_positions[i]-point;
        const auto rank=std::make_pair(delta.dot(delta),i);
        auto at=std::lower_bound(ranks.begin(),ranks.end(),rank);
        if(at!=ranks.end()) {
            std::move_backward(at,ranks.end()-1,ranks.end());
            *at=rank;
        }
        const double dx=delta[axis];
        const bool left=dx>=0;
        closest(point,ranks,left?begin:mid+1,left?mid:end,(axis+1)%3);
        // Equal distances must still compete by original sample index.
        if(dx*dx<=ranks.back().first)
            closest(point,ranks,left?mid+1:begin,left?end:mid,(axis+1)%3);
    }

    bool contains(Point2 uv) const {
        auto test=[&](const auto& part){
            return std::all_of(part.begin(),part.end(),[&](ArmPoint face){return face.dot({uv[0],uv[1],1})<=1e-8;});
        };
        if(std::abs(uv[0])<=extent&&std::abs(uv[1])<=extent) {
            auto node=&regions.front();
            while(node->child[0]) {
                int k=(uv[0]>=node->mid[0])+2*(uv[1]>=node->mid[1]);
                node=&regions[node->child[k]];
            }
            for(auto i:node->ids) if(test(parts[i])) return true;
        } else if(std::any_of(parts.begin(),parts.end(),test)) return true;
        return anchors.count(key(uv));
    }

    template<class F> bool intersections(ArmPoint point,F accept) const {
        const Point2 xy{point[0]-pivot[0],point[1]-pivot[1]};
        const double radius=cv::norm(xy),heading=std::atan2(xy.dot({-tangent[1],tangent[0]}),xy.dot(tangent));
        for (size_t i=0;i+1<angles.size();++i) {
            const double lo=angles[i],hi=angles[i+1],width=hi-lo,slope=(offsets[i+1]-offsets[i])/width;
            auto residual=[&](double a){return radius*std::sin(heading-a)-(offsets[i]+slope*(a-lo));};
            auto visit=[&](double a){
                const double fraction=(a-lo)/width;
                const Point2 u{tangent[0]*std::cos(a)-tangent[1]*std::sin(a),tangent[0]*std::sin(a)+tangent[1]*std::cos(a)};
                const double du=xy.dot(u)-(along[i]+fraction*(along[i+1]-along[i]));
                const double dv=(point[2]-(heights[i]+fraction*(heights[i+1]-heights[i])))/vertical;
                const auto uv=reference_uv+du*basis[0]+dv*basis[1];
                return contains(uv)&&accept(i,a,uv);
            };
            std::array<double,4> knots{lo,hi,hi,hi};
            int count=2;
            if (radius>Epsilon && std::abs(slope)<radius) {
                const auto turn=std::acos(-slope/radius);
                for (double phase:{heading-turn,heading+turn}) {
                    const auto angle=phase+2*Pi*std::ceil((lo-phase)/(2*Pi));
                    if (lo<angle&&angle<hi) knots[count++]=angle;
                }
            }
            std::sort(knots.begin(),knots.end());
            for (int n=0;n<count;++n) if (std::abs(residual(knots[n]))<=Epsilon&&visit(knots[n])) return true;
            for (int n=1;n<count;++n) {
                double left=knots[n-1],right=knots[n],p=residual(left);
                if (p*residual(right)>=0) continue;
                for (int k=0;k<44;++k) {
                    const double mid=(left+right)/2,f=residual(mid);
                    if (f==0.) {left=right=mid;break;}
                    if ((f>0)==(p>0)) left=mid;else right=mid;
                }
                if (visit((left+right)/2)) return true;
            }
        }
        return false;
    }

    std::array<int,3> command(Point2 uv) const {
        const auto exact=anchors.find(key(uv));
        if (exact!=anchors.end()) return exact->second;
        const auto scaled=(uv-low)/spacing;
        int i=std::clamp(static_cast<int>(scaled[0]),0,shape[0]-2);
        int j=std::clamp(static_cast<int>(scaled[1]),0,shape[1]-2);
        auto point=[&](int x,int y){return grid[x*shape[1]+y];};
        const double u=std::clamp(scaled[0]-i,0.,1.),v=std::clamp(scaled[1]-j,0.,1.);
        const auto a=(1-u)*point(i,j)+u*point(i+1,j),b=(1-u)*point(i,j+1)+u*point(i+1,j+1);
        const auto q=(1-v)*a+v*b;
        return {int(std::nearbyint(q[0])),int(std::nearbyint(q[1])),int(std::nearbyint(q[2]))};
    }

    std::optional<Solution> solve(ArmPoint point,int yaw) const {
        std::optional<std::pair<double,double>> best;
        Point2 uv;
        double angle=0;
        intersections(point,[&](size_t i,double a,Point2 candidate){
            const auto c=yaw_coefficients[i];
            const double x=a-angles[i],tick=((c[0]*x+c[1])*x+c[2])*x+c[3];
            const auto score=std::make_pair(std::abs(tick-yaw),tick);
            if (!best||score<*best) { uv=candidate;angle=a;best=score; }
            return false;
        });
        if (!best) return {};
        const auto q=command(uv);
        return Solution{{int(std::nearbyint(best->second)),q[0],q[1],q[2]},angle*180./Pi};
    }

    std::optional<ArmPoint> offset(const Solution& s) const {
        if (auto q=full.lookup(s.ticks)) return rotate(*q,tag_offset);
        if (auto q=planar.lookup({s.ticks[1],s.ticks[2],s.ticks[3]})) {
            const double half=(s.yaw-base_yaw)*Pi/360.;
            return rotate({0.,0.,std::sin(half),std::cos(half)},rotate(*q,tag_offset));
        }
        return {};
    }

    bool pointInLimits(const std::array<int,4>& ticks,bool postReturn=false) const {
        for (int i=0;i<6;++i) {
            const auto& axis=servo.at(i);
            const auto limits=postReturn
                ?std::array<int,2>{axis.at("min_ticks").get<int>(),axis.at("max_ticks").get<int>()}
                :axis.at("calibrated_limits").get<std::array<int,2>>();
            auto q=i<4?ticks[i]:fixed[i-4];
            if (q<limits[0]||q>limits[1]||q<0||q>4095) return false;
        }
        return true;
    }
};

ArmLookup::ArmLookup(const json& table):data_(std::make_shared<Data>(table)) {}
json ArmLookup::workspace() const {return data_->meta;}
const json& ArmLookup::servos() const {return data_->servo;}
const std::array<int,2>& ArmLookup::fixed() const {return data_->fixed;}
const std::optional<std::array<int,4>>& ArmLookup::homeTicks() const {return data_->home_ticks;}
const std::optional<ArmLevelModel>& ArmLookup::levelModel() const {return data_->level_model;}
std::optional<int> ArmLookup::gripperClose() const {return data_->gripper_close;}
std::optional<int> ArmLookup::gripperOpen() const {return data_->gripper_open;}

ArmPoint ArmLookup::radial(ArmPoint tag) const {return aligned(tag-data_->center);}
ArmPoint ArmLookup::aligned(ArmPoint delta) const {return data_->rotation*delta;}

ArmPoint ArmLookup::trackingPoint(ArmPoint exact,ArmPoint gap) const {
    const auto& d=*data_;
    const auto v=aligned(exact-d.center);
    const double r=std::hypot(v[0],v[1]);
    const double x=r>1e-6?v[0]/r:1.,y=r>1e-6?v[1]/r:0.;
    return exact+d.rotation.t()*ArmPoint(-gap[0]*x-gap[1]*y,-gap[0]*y+gap[1]*x,gap[2]);
}

bool ArmLookup::reachable(ArmLookupResult& result) const {
    if (!result.ticks) return false;
    if (const auto& level=data_->level_model) {
        auto& t=*result.ticks;
        t[3]=level->wrist(t[1],t[2]);
        if (!data_->pointInLimits(t)) {
            result.ticks.reset();
            result.reason="目标超出水平腕部行程";
            return false;
        }
    }
    return true;
}

std::array<int,4> ArmLookup::returnPose(const json& config) const {
    const auto& d=*data_;
    if (!d.level_model||!d.home_ticks) throw std::runtime_error("抓取后回程需要水平标定和原点");
    auto ticks=*d.home_ticks;
    if (config.at("post_custom").get<int>()) {
        const ArmPoint uvh(config.at("post_u_mm").get<double>(),config.at("post_v_mm").get<double>(),
                           config.at("post_h_mm").get<double>());
        const auto solution=d.solve(d.origin+d.axes.t()*uvh,d.home);
        if (!solution||uvh[2]<config.at("min_height_mm").get<int>()||!d.pointInLimits(solution->ticks,true))
            throw std::runtime_error("抓取后姿态不可达，请检查 U/V/H 和关节限位");
        ticks=solution->ticks;
    }
    ticks[3]=d.level_model->wrist(ticks[1],ticks[2]);
    if (!d.pointInLimits(ticks,true)) throw std::runtime_error("抓取后姿态无法保持水平");
    return ticks;
}

// Validate every projection with the inverse model, including wrist and H.
ArmLookupResult ArmLookup::nearest(ArmPoint target,std::optional<int> yaw,const ArmLookupResult& previous,double min_height,double max_height) const {
    const auto& d=*data_;
    const auto desired=aligned(target)+d.origin;
    const double heading=std::atan2(desired[1]-d.pivot[1],desired[0]-d.pivot[0]);
    const double middle=(d.angles.front()+d.angles.back())*.5;
    struct Candidate {double distance;ArmPoint point;size_t index;};
    std::vector<Candidate> ranks;
    ranks.reserve(d.orbits.size()+d.tag_positions.size());
    auto add=[&](ArmPoint p,size_t index){
        const auto delta=p-desired;
        ranks.push_back({delta.dot(delta),p,index});
    };
    for(const auto& arc:d.orbits) {
        if (!trackingHeightAllowed((d.axes*(d.full.positions[arc.index]-d.origin))[2],min_height,max_height)) continue;
        const double a=middle+std::remainder(heading-arc.phase-middle,2*Pi);
        const double margin=std::min(.01,(d.angles.back()-d.angles.front())*.1);
        const double theta=arc.phase+std::clamp(a,d.angles.front()+margin,d.angles.back()-margin);
        add({d.pivot[0]+arc.radius*std::cos(theta),d.pivot[1]+arc.radius*std::sin(theta),arc.height},arc.index);
    }
    for(size_t i=0;i<d.tag_positions.size();++i)
        if (trackingHeightAllowed((d.axes*(d.full.positions[i]-d.origin))[2],min_height,max_height)) add(d.tag_positions[i],i);
    auto end=ranks.begin()+std::min<size_t>(32,ranks.size());
    std::partial_sort(ranks.begin(),end,ranks.end(),[](const auto& a,const auto& b){return a.distance<b.distance;});
    ArmLookupResult best;
    double score=1e100;
    auto accept=[&](ArmLookupResult r){
        if (!reachable(r)||!r.uvh||!trackingHeightAllowed((*r.uvh)[2],min_height,max_height)) return false;
        const double change=previous.ticks?cv::norm(*r.target_camera-*previous.target_camera):0.;
        const double cost=cv::norm(*r.target_camera-target)+.12*std::min(change,40.);
        if (cost<score) {score=cost;best=r;}
        return true;
    };
    auto refine=[&](ArmLookupResult r){
        if (!accept(r)) return;
        auto outside=target;
        for(int i=0;i<9&&cv::norm(outside-*r.target_camera)>1.;++i) {
            auto mid=.5*(outside+*r.target_camera);
            auto trial=query(mid,yaw,r.offset,ArmPoint(0,0,0));
            if (accept(trial)) r=trial;else outside=mid;
        }
    };
    if (previous.ticks) refine(previous);
    int valid=0;
    for(auto it=ranks.begin();it!=end;++it) {
        auto trial=query(d.rotation.t()*(it->point-d.origin),yaw,d.measured_offsets[it->index],ArmPoint(0,0,0));
        if (accept(trial)&&++valid>=3) break;
    }
    if (best.ticks) refine(best);
    // A different lobe may win by a few mm. Approach it with verified
    // intermediate poses instead of jumping across an unmeasured chord.
    if (previous.ticks&&best.ticks) {
        const auto start=*previous.target_camera;
        const auto delta=*best.target_camera-start;
        const double distance=cv::norm(delta);
        if (distance>10.) {
            const auto direction=delta/distance;
            const auto inward=(start-target)/std::max(1.,cv::norm(start-target));
            auto step=[&](ArmPoint v) {
                // Match the board's original fused multiply-add even when
                // inlining changes after rebuilding the search index.
                const double scale=1./std::max(1.,cv::norm(v)/10.);
                ArmPoint p;
                for(int i=0;i<3;++i) p[i]=std::fma(v[i],scale,start[i]);
                auto trial=query(p,yaw,previous.offset,ArmPoint(0,0,0));
                if (!reachable(trial)||!trial.uvh||!trackingHeightAllowed((*trial.uvh)[2],min_height,max_height)) return false;
                best=trial;
                return true;
            };
            for(double length:{10.,5.,2.}) {
                if (step(length*direction)||step(length*direction+2.*inward)||
                    step(length*direction+5.*inward)) return best;
            }
            for(int k=0;k<3;++k) {
                ArmPoint v(0,0,0);v[k]=5.;
                if (step(5.*direction+v)||step(5.*direction-v)) return best;
            }
            if (previous.uvh && trackingHeightAllowed((*previous.uvh)[2],min_height,max_height)) return previous;
            return {};
        }
    }
    return best;
}

ArmLookupResult ArmLookup::query(ArmPoint tag,std::optional<int> yaw,std::optional<ArmPoint> seed,
                                 std::optional<ArmPoint> extension) const {
    const auto& d=*data_;
    ArmLookupResult out;
    const auto ext=extension.value_or(ArmPoint(d.standoff,0.,0.));
    // The radial length and yaw belong to the gravity-aligned XY plane.
    // Keep zero-offset queries exact for already compensated and boundary points.
    ArmPoint target=tag;
    if (ext[0]!=0. || ext[1]!=0. || ext[2]!=0.) {
        const auto delta=d.rotation*(tag-d.center);
        const double radius=std::hypot(delta[0],delta[1]);
        if (!std::isfinite(radius)||!std::isfinite(ext[0])||ext[0]<0.||
            (ext[0]>0. && (radius<=Epsilon || radius+Epsilon<ext[0]))) {
            out.reason="飞机 Tag 到转轴的水平距离小于 XY 外伸量，或坐标无效";return out;
        }
        const double scale=ext[0]==0. ? 1. : std::max(0.,1.-ext[0]/radius);
        const double angle=ext[1]*CV_PI/180.,c=std::cos(angle),s=std::sin(angle);
        target=d.center+d.rotation.t()*ArmPoint(scale*(c*delta[0]+s*delta[1]),
                                               scale*(c*delta[1]-s*delta[0]),delta[2]-ext[2]);
    }
    if (!std::isfinite(cv::norm(target)) || cv::norm(tag,cv::NORM_L1)>1e5 ||
        cv::norm(target,cv::NORM_L1)>1e5) {
        out.reason="飞机 Tag 或追踪目标坐标无效";return out;
    }
    out.target_camera=target;
    auto metric=target;
    if (!d.correction.is_null()) {
        metric *= d.correction.at("scale").get<double>();
        if (d.correction.contains("depth_mm")) {
            const auto center=vector<3>(d.correction.at("center_mm"));
            const auto bounds=d.correction.at("bounds_mm");
            for (int i=0;i<3;++i) if (target[i]<bounds.at(i).at(0).get<double>()||target[i]>bounds.at(i).at(1).get<double>()) {
                out.reason="视觉坐标超出二次深度修正覆盖范围";return out;
            }
            const auto delta=(target-center)/d.correction.at("radius_mm").get<double>();
            const double x=delta[0],y=delta[1],z=delta[2];
            const auto w=vector<6>(d.correction.at("depth_mm"));
            metric[2]+=w.dot({x*x,y*y,z*z,x*y,x*z,y*z});
        }
    }
    const auto point=d.rotation*metric+d.origin;
    auto project=[&](ArmPoint p){out.target_arm=p;out.uvh=d.axes*(p-d.origin);};
    auto solved=[&](const Solution& s){
        if (!d.pointInLimits(s.ticks)) {out.reason="查表指令超出已标定舵机行程";return;}
        out.ticks=s.ticks;out.yaw_deg=s.yaw;out.reason="目标在可查表范围内";
    };
    const int branch=yaw.value_or(d.home);
    project(seed?point-*seed:point);
    if (cv::norm(d.tag_offset)==0.) {
        if (auto s=d.solve(point,branch)) solved(*s);else out.reason="目标超出已标定的三维可查询范围";
        return out;
    }
    auto converge=[&](ArmPoint offset) {
        for (int i=0;i<12;++i) {
            const auto s=d.solve(point-offset,branch);
            if (!s) break;
            const auto estimate=d.offset(*s);
            if (!estimate) break;
            if (cv::norm(*estimate-offset)<=.5) {
                project(point-offset);out.offset=estimate;solved(*s);
                return true;
            }
            offset+=.6*(*estimate-offset);
        }
        return false;
    };
    if (seed&&converge(*seed)) return out;
    Data::Ranks nearest;
    nearest.fill({std::numeric_limits<double>::infinity(),d.tag_positions.size()});
    d.closest(point,nearest,0,d.order.size(),0);
    for (const auto& rank:nearest)
        if (rank.second<d.measured_offsets.size()&&converge(d.measured_offsets[rank.second])) return out;
    if (nearest.front().second<d.measured_offsets.size())
        project(point-d.measured_offsets[nearest.front().second]);
    out.reason="目标超出可查范围，或该位置无法估计 Tag 安装偏移";
    return out;
}

json ArmLookup::slice(int index) const {
    const auto& d=*data_;
    const auto range=vector<2>(d.meta.at("heights_mm"));
    const auto low=vector<2>(d.meta.at("low_uv_mm"));
    const auto size=d.meta.at("size").get<std::array<int,2>>();
    const double step=d.meta.at("step_mm").get<double>();
    if (index<0||index>48||size[0]<1||size[0]>70||size[1]<1||size[1]>70)
        throw std::runtime_error("查表切片索引无效");
    const double height=range[0]+(range[1]-range[0])*index/48.;
    std::string mask;
    mask.reserve(size[0]*size[1]);
    for (int row=0;row<size[1];++row) for (int col=0;col<size[0];++col) {
        const ArmPoint point=d.axes.t()*ArmPoint(low[0]+(col+.5)*step,low[1]+(row+.5)*step,height)+d.origin;
        const bool in=d.intersections(point,[](size_t,double,Point2){return true;});
        mask.push_back(in?'1':'0');
    }
    return {{"key",d.meta.at("key")},{"index",index},{"height_mm",height},{"mask",mask}};
}
}
