#include "interpolation.hpp"
#include "curve_math.hpp"
#include <limits>
#include <stdexcept>

namespace bindu::execution {
namespace {
void check(bool ok,const char* message) { if(!ok) throw std::invalid_argument(message); }
bool finite(const std::vector<double>& v) {
    return std::all_of(v.begin(),v.end(),[](double x){return std::isfinite(x);});
}
void validate(const JointState& s,size_t n) {
    check(n>0&&n<=256&&s.q.size()==n&&s.v.size()==n&&s.a.size()==n&&
          finite(s.q)&&finite(s.v)&&finite(s.a),"INVALID_REFERENCE_STATE");
}
void validate(const JointLimits& limits,const JointState& s) {
    validate(s,limits.size());
    for(size_t i=0;i<limits.size();++i) {
        const auto& l=limits[i];AdaptiveStream checked(l);
        check(s.q[i]>=l.lower-1e-9&&s.q[i]<=l.upper+1e-9&&std::abs(s.v[i])<=l.velocity+1e-9&&
              std::abs(s.a[i])<=l.acceleration+1e-9,"INITIAL_DYNAMIC_LIMIT");
    }
}
JointState rest(const std::vector<double>& q) {
    return {q,std::vector<double>(q.size()),std::vector<double>(q.size()),std::vector<double>(q.size())};
}
bool moving(const JointState& s) {
    for(double v:s.v) if(std::abs(v)>1e-8) return true;
    for(double a:s.a) if(std::abs(a)>1e-8) return true;
    return false;
}
State advance_cubic(State s,double t) {
    return {s.q+s.v*t+s.a*t*t/2+s.j*t*t*t/6,
            s.v+s.a*t+s.j*t*t/2,s.a+s.j*t,s.j};
}
// The adaptive primitive allocates and certifies brakes: use it only while
// preparing. Split the group at every axis's exact phase boundary, so the
// periodic sampler evaluates the planned cubics without fitting/clipping them.
bool stream_prefix(const JointLimits& limits,const JointState& initial,
        const std::vector<double>& goal,double start,Curves& curves,JointState& final) {
    constexpr int steps=30;
    constexpr double period=.001;
    std::vector<AdaptiveStream> streams;streams.reserve(limits.size());
    for(size_t i=0;i<limits.size();++i) {
        auto l=limits[i];
        // Endpoint capture belongs to the finite tail, not the short prefix.
        l.capture_wait=std::max(l.capture_wait,(steps+1)*period);
        streams.emplace_back(l);
        if(!streams.back().reset(0.,{initial.q[i],initial.v[i],initial.a[i],0.}) ||
           !streams.back().target(0.,goal[i],std::numeric_limits<double>::max())) return false;
    }
    for(int tick=0;tick<steps;++tick) {
        std::vector<double> knots{0.,period};
        for(auto& stream:streams) {
            if(!stream.step((tick+1)*period)) return false;
            double elapsed=0.;
            for(const auto& piece:stream.pieces()) {
                if(!piece.controls.empty()) return false;
                elapsed+=piece.duration;
                if(elapsed>0.&&elapsed<period) knots.push_back(elapsed);
            }
        }
        std::sort(knots.begin(),knots.end());
        knots.erase(std::unique(knots.begin(),knots.end(),
            [](double a,double b){return std::abs(a-b)<1e-12;}),knots.end());
        for(size_t k=1;k<knots.size();++k) {
            // Leave bounded room for the certified convergence/stop tail.
            if(curves.size()>=PreparedSegment::max_pieces/2) return false;
            const double begin=knots[k-1],duration=knots[k]-begin;
            std::shared_ptr<Curve> joint;
            for(const auto& stream:streams) {
                double elapsed=0.;const Piece* selected=nullptr;
                for(const auto& piece:stream.pieces()) {
                    if(begin+duration/2<elapsed+piece.duration) {selected=&piece;break;}
                    elapsed+=piece.duration;
                }
                if(!selected) return false;
                const auto first=advance_cubic(selected->initial,begin-elapsed);
                const Piece clipped{first,advance_cubic(first,duration),duration,{},0.,0.};
                auto axis=std::make_shared<Curve>(start+tick*period+begin,clipped);
                if(!joint) joint=std::move(axis);else joint->append_axis(*axis);
            }
            curves.push_back(std::move(joint));
        }
    }
    for(const auto& stream:streams) {
        const auto s=stream.state();
        final.q.push_back(s.q);final.v.push_back(s.v);final.a.push_back(s.a);
    }
    return true;
}
}
Curve::Curve(double begin,double dt,const JointState& initial,const JointState& final):start(begin),duration(dt) {
    check(std::isfinite(start)&&std::isfinite(dt)&&dt>0.&&std::isfinite(start+dt),"INVALID_CURVE_TIME");
    validate(initial,initial.q.size());validate(final,initial.q.size());
    for(size_t i=0;i<initial.q.size();++i) {
        const double q=initial.q[i],v=initial.v[i],a=initial.a[i],p=final.q[i],w=final.v[i],b=final.a[i];
        std::array<std::vector<double>,4> orders;
        orders[0]={q,q+v*dt/5,q+2*v*dt/5+a*dt*dt/20,p-2*w*dt/5+b*dt*dt/20,p-w*dt/5,p};
        for(int k=1;k<4;++k) orders[k]=detail::deriv(orders[k-1],dt);
        axes.push_back(std::move(orders));
    }
}
JointState Curve::sample(double now) const {
    JointState s;
    s.q.resize(axes.size());s.v.resize(axes.size());s.a.resize(axes.size());s.j.resize(axes.size());
    check(sample_into(now,s.q.data(),s.v.data(),s.a.data(),s.j.data(),axes.size()),"INVALID_SAMPLE_TIME_OR_CURVE");
    return s;
}
bool Curve::sample_into(double now,double* q,double* v,double* a,double* j,size_t capacity) const noexcept {
    if(!std::isfinite(now)||!q||!v||!a||!j||axes.empty()||axes.size()>PreparedSegment::max_axes||capacity<axes.size()||
       !std::isfinite(start)||!std::isfinite(duration)||duration<=0.) return false;
    for(const auto& orders:axes)
        for(const auto& p:orders) if(p.empty()||p.size()>6) return false;
    const double elapsed=std::clamp(now-start,0.,duration);
    const double u=source_duration_>0.?(elapsed+source_elapsed_)/source_duration_:elapsed/duration;
    for(size_t i=0;i<axes.size();++i) {
        const auto& orders=axes[i];
        q[i]=detail::eval_fixed(orders[0],u);v[i]=detail::eval_fixed(orders[1],u);
        a[i]=detail::eval_fixed(orders[2],u);j[i]=detail::eval_fixed(orders[3],u);
    }
    return true;
}
Curve::Curve(double begin,const Piece& piece):start(begin),duration(piece.duration) {
    check(std::isfinite(duration)&&duration>0.,"INVALID_PIECE_TIME");
    std::array<std::vector<double>,4> orders;
    if(!piece.controls.empty()) {
        source_duration_=piece.source_duration;source_elapsed_=piece.source_elapsed;
        orders[0]=piece.controls;
        for(int k=1;k<4;++k) orders[k]=detail::deriv(orders[k-1],source_duration_);
    } else {
        const auto s=piece.initial;const double t=duration,j=s.j;
        cubic_initial_.push_back(s);
        orders[0]={s.q,s.q+s.v*t/3,s.q+2*s.v*t/3+s.a*t*t/6,
                   s.q+s.v*t+s.a*t*t/2+j*t*t*t/6};
        orders[1]={s.v,s.v+s.a*t/2,s.v+s.a*t+j*t*t/2};
        orders[2]={s.a,s.a+j*t};orders[3]={j};
    }
    axes.push_back(std::move(orders));
}
Curve::Curve(const CurveDescriptor& d):start(d.start),duration(d.duration),
    source_duration_(d.source_duration),source_elapsed_(d.source_elapsed) {
    check(std::isfinite(start)&&std::isfinite(duration)&&duration>0.&&std::isfinite(end())&&end()>start&&
          std::isfinite(source_duration_)&&std::isfinite(source_elapsed_)&&source_duration_>=0.&&
          source_elapsed_>=0.,"INVALID_CURVE_DESCRIPTION_TIME");
    check(source_duration_>0.?(source_elapsed_+duration<=source_duration_+1e-9):source_elapsed_==0.,
          "INVALID_CURVE_DESCRIPTION_TIME");
    check(!d.controls.empty()&&d.controls.size()<=PreparedSegment::max_axes,"INVALID_CURVE_DESCRIPTION_AXES");
    for(const auto& p:d.controls) {
        check((p.size()==4||p.size()==6)&&finite(p),"INVALID_CURVE_DESCRIPTION_CONTROLS");
        std::array<std::vector<double>,4> orders;orders[0]=p;
        for(int k=1;k<4;++k) orders[k]=detail::deriv(orders[k-1],source_duration_>0.?source_duration_:duration);
        axes.push_back(std::move(orders));
    }
}
CurveDescriptor Curve::describe() const {
    CurveDescriptor d{start,duration,source_duration_,source_elapsed_,{}};
    d.controls.reserve(axes.size());for(const auto& orders:axes) d.controls.push_back(orders[0]);
    return d;
}
void Curve::append_axis(const Curve& axis) {
    check(axis.start==start&&axis.duration==duration&&axis.axes.size()==1&&
          axis.cubic_initial_.size()==1&&cubic_initial_.size()==axes.size(),"INVALID_BRAKE_AXIS");
    axes.push_back(axis.axes.front());cubic_initial_.push_back(axis.cubic_initial_.front());
}
bool Curve::valid(const JointLimits& limits) const {
    check(limits.size()==axes.size(),"DIMENSION_MISMATCH");
    for(size_t i=0;i<axes.size();++i) {
        const auto& l=limits[i];AdaptiveStream checked(l);
        if(i<cubic_initial_.size()&&cubic_initial_[i]) {
            const auto initial=*cubic_initial_[i];
            if(!AdaptiveStream::valid_phase(l,{initial,duration,initial.j})) return false;
            continue;
        }
        const double low[]={l.lower,-l.velocity,-l.acceleration,-l.jerk};
        const double high[]={l.upper,l.velocity,l.acceleration,l.jerk};
        for(int k=0;k<4;++k) if(!detail::bounded(axes[i][k],low[k],high[k])) return false;
    }
    return true;
}
JointState sample(const Curves& curves,double now) {
    check(std::isfinite(now),"INVALID_SAMPLE_TIME");
    check(!curves.empty(),"EMPTY_TRAJECTORY");
    for(const auto& c:curves) if(now<c->end()) return c->sample(now);
    auto result=curves.back()->sample(curves.back()->end());
    result.j.assign(result.q.size(),0.);return result;
}
Curves fit_stop(const JointLimits& limits,const JointState& state,double start,double timeout) {
    validate(limits,state);check(std::isfinite(timeout)&&timeout>0.,"INVALID_STOP_TIMEOUT");
    double duration=.02;
    for(int attempt=0;attempt<70&&duration<=timeout;++attempt,duration*=1.12) {
        auto goal=state.q;
        for(size_t i=0;i<goal.size();++i) goal[i]+=state.v[i]*duration/2+state.a[i]*duration*duration/12;
        auto c=std::make_shared<Curve>(start,duration,state,rest(goal));
        if(c->valid(limits)) return {c};
    }
    // Adaptive online states carry a certified jerk-limited brake even when a
    // single quintic stop cannot fit. Split at every axis's phase boundary.
    std::vector<Brake> brakes(limits.size());std::vector<double> knots{0.};
    for(size_t i=0;i<limits.size();++i) {
        check(AdaptiveStream::brake(limits[i],{state.q[i],state.v[i],state.a[i],0.},brakes[i]),"NO_FEASIBLE_STOP");
        double elapsed=0.;for(const auto& phase:brakes[i].phases) {elapsed+=phase.duration;knots.push_back(elapsed);}
        check(elapsed<=timeout,"NO_FEASIBLE_STOP");
    }
    std::sort(knots.begin(),knots.end());knots.erase(std::unique(knots.begin(),knots.end()),knots.end());
    Curves curves;
    for(size_t i=1;i<knots.size();++i) {
        if(knots[i]-knots[i-1]<1e-12) continue;
        std::shared_ptr<Curve> c;
        for(const auto& brake:brakes) {
            auto initial=brake.sample(knots[i-1]);
            initial.j=brake.sample((knots[i]+knots[i-1])/2).j;
            const Piece piece{initial,brake.sample(knots[i]),knots[i]-knots[i-1],{},0.,0.};
            auto axis=std::make_shared<Curve>(start+knots[i-1],piece);
            if(!c) c=axis;else c->append_axis(*axis);
        }
        check(c->valid(limits),"NO_FEASIBLE_STOP");curves.push_back(c);
    }
    check(!curves.empty(),"NO_FEASIBLE_STOP");return curves;
}
Curves fit_target(const JointLimits& limits,const JointState& state,const std::vector<double>& goal,
                 double start,double horizon,double stop_timeout) {
    validate(limits,state);validate(rest(goal),limits.size());
    check(std::isfinite(horizon)&&horizon>0.,"INVALID_TRANSITION_HORIZON");
    double distance=0.;
    for(size_t i=0;i<goal.size();++i) {
        check(goal[i]>=limits[i].lower&&goal[i]<=limits[i].upper,"JOINT_LIMIT");
        distance=std::max(distance,std::abs(goal[i]-state.q[i])/limits[i].velocity);
    }
    {
        // A single axis reversing does not require braking the entire group.
        // First try a C2 continuation; analytic limits certify any overshoot.
        double duration=std::max(.02,distance);
        for(int attempt=0;attempt<70&&duration<=horizon;++attempt,duration*=1.12) {
            auto c=std::make_shared<Curve>(start,duration,state,rest(goal));
            if(c->valid(limits)) return {c};
        }
    }
    if(moving(state)) {
        auto prefix=fit_stop(limits,state,start,stop_timeout);
        const double end=prefix.back()->end();auto stopped=sample(prefix,end);
        // Normalize certified numerical endpoint residuals before recursion.
        stopped.v.assign(goal.size(),0.);stopped.a.assign(goal.size(),0.);
        auto suffix=fit_target(limits,stopped,goal,end,horizon,stop_timeout);
        prefix.insert(prefix.end(),suffix.begin(),suffix.end());return prefix;
    }
    throw std::invalid_argument("NO_FEASIBLE_CONTINUATION");
}
Curves fit_timed(const JointLimits& limits,const JointState& initial,const std::vector<JointState>& points,
                 const std::vector<double>& times,double start,bool chunk,double stop_timeout) {
    validate(limits,initial);
    check(std::isfinite(start),"INVALID_TRAJECTORY_TIME");
    check(!points.empty()&&points.size()<=1024&&points.size()==times.size()&&finite(times),"INVALID_TRAJECTORY_TIME");
    for(size_t i=0;i<points.size();++i) {
        validate(points[i],limits.size());
        if(i) check(times[i]>times[i-1],"INVALID_TRAJECTORY_TIME");
    }
    if(!chunk) {
        for(double x:points.back().v) check(std::abs(x)<=1e-9,"FINITE_ENDPOINT_NOT_AT_REST");
        for(double x:points.back().a) check(std::abs(x)<=1e-9,"FINITE_ENDPOINT_NOT_AT_REST");
    }
    Curves curves;auto previous=initial;const double switch_time=start;
    for(size_t i=0;i<points.size();++i) {
        if(times[i]<=switch_time+1e-5) {
            if(chunk) continue;
            throw std::invalid_argument("EXPIRED_TRAJECTORY_PREFIX");
        }
        check(times[i]-start>=1e-5,"TRAJECTORY_INTERVAL_TOO_SHORT");
        auto c=std::make_shared<Curve>(start,times[i]-start,previous,points[i]);
        if(!c->valid(limits)) {
            // Only the new connection to the first future knot may be shaped.
            // Preserve every supplied knot's absolute time and derivatives.
            // Saturated adaptive states may need a braking prefix before a
            // feasible quintic connection; never retime the caller's knots.
            check(curves.empty()&&moving(previous),"TRAJECTORY_DYNAMIC_LIMIT");
            Curves brake;
            try {brake=fit_stop(limits,previous,start,stop_timeout);}
            catch(const std::invalid_argument&){throw std::invalid_argument("TRAJECTORY_DYNAMIC_LIMIT");}
            const double end=brake.back()->end();
            check(times[i]-end>=1e-5,"TRAJECTORY_DYNAMIC_LIMIT");
            c=std::make_shared<Curve>(end,times[i]-end,sample(brake,end),points[i]);
            check(c->valid(limits),"TRAJECTORY_DYNAMIC_LIMIT");
            curves=std::move(brake);
        }
        curves.push_back(c);
        previous=points[i];start=times[i];
    }
    check(!curves.empty(),"EXPIRED_TRAJECTORY_PREFIX");
    if(chunk) {auto tail=fit_stop(limits,previous,start,stop_timeout);curves.insert(curves.end(),tail.begin(),tail.end());}
    return curves;
}
PreparedSegment PreparedSegment::from_curves(const Curves& curves,const JointLimits& limits) {
    check(!curves.empty()&&curves.size()<=max_pieces&&!limits.empty()&&limits.size()<=max_axes,"INVALID_PREPARED_LAYOUT");
    PreparedSegment result;result.axes_=limits.size();result.curves_.reserve(curves.size());
    JointState previous;
    for(const auto& c:curves) {
        check(c&&std::isfinite(c->start)&&std::isfinite(c->duration)&&c->duration>0.&&
              std::isfinite(c->end())&&c->end()>c->start&&c->valid(limits),"INVALID_PREPARED_CURVE");
        const auto initial=c->sample(c->start);
        if(!result.curves_.empty()) {
            check(std::abs(c->start-result.end())<=1e-9&&c->end()>result.end(),"PREPARED_TIME_GAP");
            for(size_t i=0;i<limits.size();++i)
                check(std::abs(initial.q[i]-previous.q[i])<=2e-5&&
                      std::abs(initial.v[i]-previous.v[i])<=2e-4&&
                      std::abs(initial.a[i]-previous.a[i])<=2e-3,"PREPARED_STATE_GAP");
        }
        result.curves_.push_back(std::make_shared<Curve>(*c));
        previous=c->sample(c->end());
    }
    // A prepared target/stop holds after its endpoint. A moving endpoint must
    // have a certified stop tail before it can be used by this sampler.
    check(!moving(previous),"PREPARED_ENDPOINT_NOT_AT_REST");
    return result;
}
PreparedSegment PreparedSegment::target(const JointLimits& limits,const JointState& initial,
        const std::vector<double>& goal,double start,double horizon,double stop_timeout) {
    return from_curves(fit_target(limits,initial,goal,start,horizon,stop_timeout),limits);
}
PreparedSegment PreparedSegment::parallel(const std::vector<PreparedSegment>& groups,const JointLimits& limits) {
    check(!groups.empty(),"EMPTY_TRAJECTORY");
    const double begin=groups.front().start();
    std::vector<double> knots{begin};
    for(const auto& group:groups) {
        check(group.pieces()&&group.start()==begin,"PREPARED_TIME_GAP");
        for(const auto& c:group.curves_) knots.push_back(c->end());
    }
    std::sort(knots.begin(),knots.end());
    knots.erase(std::unique(knots.begin(),knots.end()),knots.end());
    const auto split=[](std::vector<double> p,double u) {
        std::vector<double> left{p.front()},right{p.back()};
        while(p.size()>1) {
            for(size_t i=1;i<p.size();++i) p[i-1]=(1-u)*p[i-1]+u*p[i];
            p.pop_back();left.push_back(p.front());right.push_back(p.back());
        }
        std::reverse(right.begin(),right.end());
        return std::make_pair(left,right);
    };
    Curves curves;
    std::vector<size_t> cursor(groups.size(),0);
    for(size_t k=1;k<knots.size();++k) {
        auto joined=std::make_shared<Curve>(*groups.front().curves_.front());
        joined->start=knots[k-1];joined->duration=knots[k]-knots[k-1];
        joined->source_duration_=joined->source_elapsed_=0.;
        joined->axes.clear();joined->cubic_initial_.clear();
        for(size_t g=0;g<groups.size();++g) {
            const auto& group=groups[g];
            if(joined->start>=group.end()) {
                // Target groups end at rest; keep the completed group fixed.
                for(double q:group.sample(group.end()).q) {
                    joined->axes.push_back({std::vector<double>(6,q),{0.},{0.},{0.}});
                    joined->cubic_initial_.push_back(std::nullopt);
                }
                continue;
            }
            while(group.curves_[cursor[g]]->end()<=joined->start) ++cursor[g];
            const auto& c=*group.curves_[cursor[g]];
            const double clock=c.source_duration_>0.?c.source_duration_:c.duration;
            const double offset=c.source_duration_>0.?c.source_elapsed_:0.;
            const double lo=std::clamp((joined->start-c.start+offset)/clock,0.,1.);
            const double hi=std::clamp((knots[k]-c.start+offset)/clock,0.,1.);
            for(size_t axis=0;axis<c.axes.size();++axis) {
                auto orders=c.axes[axis];
                // Subdivide every derivative directly. Differencing nearly
                // equal position controls on sub-nanosecond pieces is unstable.
                for(auto& p:orders) {
                    if(hi<1.) p=split(p,hi).first;
                    if(lo>0.) p=split(p,lo/hi).second;
                }
                joined->axes.push_back(std::move(orders));
                if(axis<c.cubic_initial_.size()&&c.cubic_initial_[axis])
                    joined->cubic_initial_.push_back(advance_cubic(*c.cubic_initial_[axis],joined->start-c.start));
                else joined->cubic_initial_.push_back(std::nullopt);
            }
        }
        curves.push_back(std::move(joined));
    }
    return from_curves(curves,limits);
}
PreparedSegment PreparedSegment::stream_target(const JointLimits& limits,const JointState& initial,
        const std::vector<double>& goal,double start,double horizon,double stop_timeout) {
    validate(limits,initial);validate(rest(goal),limits.size());
    check(std::isfinite(start)&&std::isfinite(horizon)&&horizon>0.&&
          std::isfinite(stop_timeout)&&stop_timeout>0.,"INVALID_STREAM_TIME");
    for(size_t i=0;i<goal.size();++i)
        check(goal[i]>=limits[i].lower&&goal[i]<=limits[i].upper,"JOINT_LIMIT");
    // Repeated updates must not indefinitely postpone endpoint capture. This
    // selects the existing exact convergence curve, never a position deadband.
    bool near_rest=true;
    for(size_t i=0;i<goal.size();++i)
        near_rest=near_rest&&std::abs(goal[i]-initial.q[i])<=1e-6&&std::abs(initial.v[i])<=1e-4;
    if(!near_rest&&horizon>.03) {
        try {
            Curves curves;JointState next;
            if(stream_prefix(limits,initial,goal,start,curves,next)) {
                auto tail=fit_target(limits,next,goal,start+.03,horizon-.03,stop_timeout);
                curves.insert(curves.end(),tail.begin(),tail.end());
                return from_curves(curves,limits);
            }
        } catch(const std::invalid_argument&) {
            // A short prefix may have no certifiable continuation (e.g. near
            // a joint boundary). The original full curve must still pass all
            // original limits; never clip axes or substitute a measured seed.
        }
    }
    return target(limits,initial,goal,start,horizon,stop_timeout);
}
PreparedSegment PreparedSegment::tracking_target(const JointLimits& limits,const JointState& initial,
        const std::vector<double>& goal,const std::vector<double>& velocity_hint,
        double start,double horizon,double stop_timeout) {
    validate(limits,initial);
    auto final=rest(goal);final.v=velocity_hint;validate(final,limits.size());
    constexpr double response_time=.2,maximum_preview=.2;
    check(std::isfinite(start)&&std::isfinite(horizon)&&horizon>0.&&
          std::isfinite(stop_timeout)&&stop_timeout>0.,"INVALID_TRACKING_TIME");
    double duration=minimum_tracking_duration;bool moving_goal=false;
    for(size_t i=0;i<limits.size();++i) {
        check(goal[i]>=limits[i].lower&&goal[i]<=limits[i].upper,"JOINT_LIMIT");
        check(std::abs(velocity_hint[i])<=limits[i].velocity,"TARGET_VELOCITY_LIMIT");
        duration=std::max(duration,std::abs(goal[i]-initial.q[i])/limits[i].velocity);
        moving_goal=moving_goal||std::abs(velocity_hint[i])>1e-8;
    }
    auto fallback=target(limits,initial,goal,start,horizon,stop_timeout);
    if(moving_goal) {
        for(int attempt=0;attempt<70&&duration<horizon;++attempt,duration*=1.12) {
            // Track the velocity trend with bounded position-error correction,
            // rather than forcing a quintic to a lagging extrapolated point.
            // Correction may slow a nonzero trend by at most half; it must not
            // turn a still-advancing input into an at-rest/reversing endpoint.
            // A true input reversal changes the allowed endpoint direction.
            for(size_t i=0;i<goal.size();++i) {
                const double low=velocity_hint[i]>1e-8?.5*velocity_hint[i]:-limits[i].velocity;
                const double high=velocity_hint[i]<-1e-8?.5*velocity_hint[i]:limits[i].velocity;
                final.v[i]=std::clamp(velocity_hint[i]+(goal[i]-initial.q[i])/response_time,
                                      low,high)*std::min(1.,maximum_preview/duration);
                // Integral of the cubic Hermite velocity joining (v,a) to
                // (final.v,0). Position stays C2 without a second follower.
                final.q[i]=initial.q[i]+(initial.v[i]+final.v[i])*duration/2+
                           initial.a[i]*duration*duration/12;
            }
            bool inside=true;
            for(size_t i=0;i<goal.size();++i)
                inside=inside&&final.q[i]>=limits[i].lower&&final.q[i]<=limits[i].upper&&
                    std::abs(final.q[i]-goal[i])<=maximum_preview*limits[i].velocity;
            if(!inside) break;
            auto curve=std::make_shared<Curve>(start,duration,initial,final);
            if(!curve->valid(limits)) continue;
            try {
                // A lost or stationary stream must never freeze at a moving
                // endpoint. The ordinary target tail certifies the full return
                // to this goal; the caller's original TTL still gates execution.
                auto curves=fit_target(limits,final,goal,curve->end(),horizon-duration,stop_timeout);
                curves.insert(curves.begin(),std::move(curve));
                // A short-window position score favors catching the current
                // point and stopping over continuing a moving stream. Switching
                // between those policies creates repeated braking pulses even
                // when the target keeps advancing. Feasible continuation wins;
                // analytic limits and its finite return tail remain mandatory.
                return from_curves(curves,limits);
            } catch(const std::invalid_argument&) {
                break; // An unsafe terminal hint does not relax any limit.
            }
        }
    }
    return fallback;
}
PreparedSegment PreparedSegment::stop(const JointLimits& limits,const JointState& initial,double start,double timeout) {
    return from_curves(fit_stop(limits,initial,start,timeout),limits);
}
PreparedSegment PreparedSegment::from_description(const std::vector<CurveDescriptor>& description,const JointLimits& limits) {
    check(!description.empty()&&description.size()<=max_pieces,"INVALID_PREPARED_LAYOUT");
    Curves curves;curves.reserve(description.size());
    for(const auto& d:description) curves.push_back(std::make_shared<Curve>(d));
    return from_curves(curves,limits);
}
std::vector<CurveDescriptor> PreparedSegment::describe() const {
    std::vector<CurveDescriptor> out;out.reserve(curves_.size());
    for(const auto& c:curves_) out.push_back(c->describe());
    return out;
}
bool PreparedSegment::sample_into(double now,double* q,double* v,double* a,double* j,size_t capacity) const noexcept {
    if(curves_.empty()||!std::isfinite(now)||!q||!v||!a||!j||capacity<axes_) return false;
    // At most ceil(log2(max_pieces))+1 comparisons, including out-of-order
    // preview calls. No lazy generation, mutation, or time-proportional loop.
    const auto it=std::upper_bound(curves_.begin(),curves_.end(),now,
        [](double t,const auto& c){return t<c->end();});
    const auto& c=it==curves_.end()?curves_.back():*it;
    if(!c->sample_into(now,q,v,a,j,capacity)) return false;
    if(now>=end()) {
        // Remove certified endpoint roundoff and hold the final position.
        std::fill_n(v,axes_,0.);std::fill_n(a,axes_,0.);std::fill_n(j,axes_,0.);
    }
    return true;
}
JointState PreparedSegment::sample(double now) const {
    JointState s;s.q.resize(axes_);s.v.resize(axes_);s.a.resize(axes_);s.j.resize(axes_);
    check(sample_into(now,s.q.data(),s.v.data(),s.a.data(),s.j.data(),axes_),"INVALID_PREPARED_SAMPLE");
    return s;
}
Online::Online(const JointLimits& limits,const JointState& initial,const std::vector<double>& goal,
               double start,double period,double horizon):start_(start),period_(period),horizon_(horizon),goals_(goal),initial_(initial) {
    validate(limits,initial);validate(rest(goal),limits.size());
    check(std::isfinite(start)&&std::isfinite(period)&&period>=1e-5&&std::isfinite(horizon)&&
          horizon>=period&&horizon/period<=1000000.,"INVALID_ONLINE_TIME");
    for(size_t i=0;i<limits.size();++i) {
        auto l=limits[i];l.max_gap=std::max(l.max_gap,period);
        streams_.emplace_back(l);
        check(streams_.back().reset(start,{initial.q[i],initial.v[i],initial.a[i],0.}),"NO_FEASIBLE_INITIAL_BRAKE");
        check(streams_.back().target(start,goal[i],std::numeric_limits<double>::max()),"INVALID_ONLINE_TARGET");
    }
    paths_.resize(goal.size());planned_.assign(goal.size(),start);finished_.assign(goal.size(),false);
}
JointState Online::sample(double now) {
    check(std::isfinite(now),"INVALID_SAMPLE_TIME");
    if(now<=start_) return initial_;
    JointState result;
    for(size_t axis=0;axis<streams_.size();++axis) {
        auto& stream=streams_[axis];auto& path=paths_[axis];auto& planned=planned_[axis];
        while(planned<now&&!finished_[axis]) {
            check(planned-start_<horizon_+1e-9,"ONLINE_TRANSITION_TIMEOUT");
            const double next=planned+period_;
            check(next>planned&&stream.step(next),"ONLINE_REFERENCE_FAULT");
            double begin=planned;
            for(const auto& p:stream.pieces()) {
                if(p.duration>0.) path.push_back(std::make_shared<Curve>(begin,p));
                begin+=p.duration;
            }
            planned=next;
            const auto s=stream.state();finished_[axis]=s.q==goals_[axis]&&s.v==0.&&s.a==0.;
        }
        // At a cached boundary use the left derivative consistently, whether
        // or not a future preview has already generated the next segment.
        const auto it=std::lower_bound(path.begin(),path.end(),now,
            [](const auto& curve,double t){return curve->end()<t;});
        auto s=(it==path.end()?path.back():*it)->sample(now);
        if(finished_[axis]&&now>=path.back()->end()) s.j[0]=0.;
        result.q.push_back(s.q[0]);result.v.push_back(s.v[0]);result.a.push_back(s.a[0]);result.j.push_back(s.j[0]);
    }
    return result;
}
}  // namespace bindu::execution
