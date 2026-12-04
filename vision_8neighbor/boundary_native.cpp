// Original Moore-neighbour wall follower. No third-party source is embedded.
#include <cstdint>
#include <vector>
#include <cmath>
#include <algorithm>

// Clockwise in image coordinates, starting north.
static constexpr int dx[8] = {0,1,1,1,0,-1,-1,-1};
static constexpr int dy[8] = {-1,-1,0,1,1,1,0,-1};

extern "C" int trace_edge(const uint8_t* black, const uint8_t* road,
                          int w, int h, int x, int y, int back, int hand,
                          int capacity, int16_t* out, uint8_t* directions, int* reason) {
    // Reasons: 0 capacity, 1 image limit, 2 no continuation, 3 repeated state,
    // 4 tape tip / hairpin. Each side runs independently.
    std::vector<uint8_t> visited(static_cast<size_t>(w)*h, 0);
    *reason = 0;
    int count = 0;
    while (count < capacity) {
        if (x<1 || x>=w-1 || y<1 || y>=h-1 || !road[y*w+x]) { *reason=1; break; }
        const int index=y*w+x;
        const uint8_t state=static_cast<uint8_t>(1u<<back);
        if (visited[index]&state) { *reason=3; break; }
        visited[index]|=state;
        out[2*count]=static_cast<int16_t>(x); out[2*count+1]=static_cast<int16_t>(y);
        ++count;
        if (count>24) {
            double ix=out[14]-out[0], iy=out[15]-out[1];
            double ex=out[2*(count-1)]-out[2*(count-9)], ey=out[2*(count-1)+1]-out[2*(count-9)+1];
            double overall=std::hypot(ix,iy)*std::hypot(ex,ey);
            if(overall>1 && (ix*ex+iy*ey)/overall < -0.90) { *reason=4;break; }
            // A tape end can reverse relative to a recent diagonal leg, rather
            // than relative to the initial heading. Check only this short history.
            bool recent_reverse=false;
            for(int j=std::max(0,count-72);j+8<count-16;j+=6) {
                double px=out[2*(j+8)]-out[2*j],py=out[2*(j+8)+1]-out[2*j+1];
                double norm=std::hypot(px,py)*std::hypot(ex,ey);
                double gap=std::hypot(out[2*(count-1)]-out[2*(j+8)],out[2*(count-1)+1]-out[2*(j+8)+1]);
                if(norm>1 && (px*ex+py*ey)/norm < -0.90 && gap<w*.065) { recent_reverse=true;break; }
            }
            if(recent_reverse) { *reason=4;break; }
            int a=count-21,b=count-11,c=count-1;
            double ax=out[2*b]-out[2*a], ay=out[2*b+1]-out[2*a+1];
            double bx=out[2*c]-out[2*b], by=out[2*c+1]-out[2*b+1];
            double norm=std::hypot(ax,ay)*std::hypot(bx,by);
            if (norm>1 && (ax*bx+ay*by)/norm < -0.88) { *reason=4; break; }
        }
        int next=-1;
        for (int k=0;k<8;++k) {
            int d=(back+hand*k+16)%8;
            int qx=x+dx[d],qy=y+dy[d];
            if(qx<0||qx>=w||qy<0||qy>=h) continue;
            if(road[qy*w+qx]) { next=d;break; }
        }
        if(next<0) { *reason=2;break; }
        const int preceding=(next-hand+8)%8;
        // The preceding pixel must be actual black tape, not an unknown frame edge.
        int bx=x+dx[preceding],by=y+dy[preceding];
        if(bx<0||bx>=w||by<0||by>=h||!black[by*w+bx]) { *reason=2;break; }
        int rx=dx[preceding]-dx[next],ry=dy[preceding]-dy[next];
        int new_back=-1;
        for(int d=0;d<8;++d) if(dx[d]==rx&&dy[d]==ry) new_back=d;
        if(new_back<0) { *reason=2;break; }
        directions[count-1]=static_cast<uint8_t>(next);
        x+=dx[next];y+=dy[next];back=new_back;
    }
    return count;
}

extern "C" int first_self_crossing(const double* p,int n) {
    for(int i=0;i<n-1;++i) {
        const double ax=p[2*i],ay=p[2*i+1],dx1=p[2*i+2]-ax,dy1=p[2*i+3]-ay;
        for(int j=i+2;j<n-1;++j) {
            const double bx=p[2*j],by=p[2*j+1],dx2=p[2*j+2]-bx,dy2=p[2*j+3]-by;
            if(std::max(ax,ax+dx1)<std::min(bx,bx+dx2) || std::max(bx,bx+dx2)<std::min(ax,ax+dx1) ||
               std::max(ay,ay+dy1)<std::min(by,by+dy2) || std::max(by,by+dy2)<std::min(ay,ay+dy1)) continue;
            double cross=dx1*dy2-dy1*dx2;
            if(std::abs(cross)<1e-8) continue;
            double ox=bx-ax,oy=by-ay;
            double t=(ox*dy2-oy*dx2)/cross,u=(ox*dy1-oy*dx1)/cross;
            if(t>1e-5&&t<1-1e-5&&u>1e-5&&u<1-1e-5) return i+1;
        }
    }
    return n;
}
