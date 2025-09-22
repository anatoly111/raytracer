// raytracer.c
// Simple ray tracer: spheres, Phong shading, shadows, reflections.
// Compile: gcc -O3 -std=c99 raytracer.c -lm -o raytracer
// Run: ./raytracer > out.ppm

#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#define MAX_SPHERES 16
#define EPS 1e-6
#define INF 1e20

typedef struct { double x,y,z; } vec3;
static inline vec3 v(double x,double y,double z){ vec3 a={x,y,z}; return a; }
static inline vec3 add(vec3 a, vec3 b){ return v(a.x+b.x, a.y+b.y, a.z+b.z); }
static inline vec3 sub(vec3 a, vec3 b){ return v(a.x-b.x, a.y-b.y, a.z-b.z); }
static inline vec3 muls(vec3 a, double s){ return v(a.x*s, a.y*s, a.z*s); }
static inline vec3 mul(vec3 a, vec3 b){ return v(a.x*b.x, a.y*b.y, a.z*b.z); }
static inline double dot(vec3 a, vec3 b){ return a.x*b.x + a.y*b.y + a.z*b.z; }
static inline vec3 norm(vec3 a){ double n = sqrt(dot(a,a)); return n>0? muls(a, 1.0/n) : a; }
static inline vec3 reflect(vec3 I, vec3 N){ return sub(I, muls(N, 2.0*dot(N,I))); }
static inline double clamp01(double x){ if(x<0) return 0; if(x>1) return 1; return x; }

typedef struct {
    vec3 center;
    double radius;
    vec3 color;      // base color (RGB 0..1)
    double ka, kd, ks; // ambient/diffuse/specular coefficients
    double shininess;
    double reflect;  // 0..1 reflective factor
} Sphere;

typedef struct {
    vec3 orig;
    vec3 dir; // normalized
} Ray;

Sphere scene[MAX_SPHERES];
int sphere_count = 0;

void add_sphere(vec3 c, double r, vec3 color, double ka, double kd, double ks, double shininess, double refl){
    if(sphere_count >= MAX_SPHERES) return;
    scene[sphere_count++] = (Sphere){c, r, color, ka, kd, ks, shininess, refl};
}

// ray-sphere intersection: returns t (distance) or INF if no hit
double intersect_sphere(const Ray *ray, const Sphere *s){
    vec3 oc = sub(ray->orig, s->center);
    double a = dot(ray->dir, ray->dir);
    double b = 2.0 * dot(oc, ray->dir);
    double c = dot(oc, oc) - s->radius*s->radius;
    double disc = b*b - 4*a*c;
    if(disc < 0) return INF;
    double sq = sqrt(disc);
    double t0 = (-b - sq) / (2*a);
    double t1 = (-b + sq) / (2*a);
    if(t0 > EPS) return t0;
    if(t1 > EPS) return t1;
    return INF;
}

int find_nearest(const Ray *ray, double *t_out, int *hit_idx){
    double closest = INF; int idx = -1;
    for(int i=0;i<sphere_count;i++){
        double t = intersect_sphere(ray, &scene[i]);
        if(t < closest){
            closest = t; idx = i;
        }
    }
    if(idx==-1) return 0;
    *t_out = closest; *hit_idx = idx;
    return 1;
}

// Trace ray recursively, depth-limited. returns color in 0..1 range
vec3 trace(const Ray *ray, int depth){
    if(depth <= 0) return v(0,0,0);
    double t; int id;
    if(!find_nearest(ray, &t, &id)) return v(0.2, 0.7, 0.8); // background sky color

    const Sphere *s = &scene[id];
    vec3 hitp = add(ray->orig, muls(ray->dir, t));            // intersection point
    vec3 N = norm(sub(hitp, s->center));                      // normal at hit point
    vec3 view = muls(ray->dir, -1.0);

    // Simple scene: one point light
    vec3 light_pos = v(-5, 10, -5);
    vec3 light_color = v(1,1,1);

    // Ambient
    vec3 ambient = muls(s->color, s->ka);

    // Shadow: cast a ray from slightly offset hit point toward the light
    vec3 to_light = sub(light_pos, hitp);
    double dist_light = sqrt(dot(to_light,to_light));
    vec3 L = norm(to_light);
    Ray shadow;
    shadow.orig = add(hitp, muls(N, EPS*10));
    shadow.dir = L;
    double t_shadow; int shadow_idx;
    int in_shadow = 0;
    if(find_nearest(&shadow, &t_shadow, &shadow_idx)){
        if(t_shadow < dist_light - EPS) in_shadow = 1;
    }

    // Diffuse and specular if not in shadow
    vec3 diffuse = v(0,0,0), specular = v(0,0,0);
    if(!in_shadow){
        double lambert = fmax(0.0, dot(N, L));
        diffuse = muls(s->color, s->kd * lambert);

        vec3 R = reflect(muls(L, -1.0), N);
        double rdotv = fmax(0.0, dot(R, view));
        double spec = pow(rdotv, s->shininess);
        specular = muls(light_color, s->ks * spec);
    }

    // Local color
    vec3 local = add(ambient, add(diffuse, specular));
    // Attenuate by light color (simple)
    local = mul(local, light_color);

    // Reflection
    vec3 reflected_color = v(0,0,0);
    if(s->reflect > 0.0){
        vec3 Rdir = reflect(ray->dir, N);
        Ray Rray;
        Rray.orig = add(hitp, muls(N, EPS*10));
        Rray.dir = norm(Rdir);
        reflected_color = trace(&Rray, depth-1);
    }

    // mix local and reflection
    vec3 color = add(muls(local, 1.0 - s->reflect), muls(reflected_color, s->reflect));

    // clamp
    color.x = clamp01(color.x);
    color.y = clamp01(color.y);
    color.z = clamp01(color.z);
    return color;
}

int main(){
    // Image
    const int width = 800;
    const int height = 600;
    const int max_depth = 5;

    // Camera setup: simple pinhole
    vec3 cam_pos = v(0, 1.0, 5.0);
    vec3 cam_look = v(0, 0.5, 0);
    vec3 cam_forward = norm(sub(cam_look, cam_pos));
    vec3 world_up = v(0,1,0);
    vec3 cam_right = norm((vec3){ cam_forward.y*world_up.z - cam_forward.z*world_up.y,
                                  cam_forward.z*world_up.x - cam_forward.x*world_up.z,
                                  cam_forward.x*world_up.y - cam_forward.y*world_up.x });
    // ensure right is correct if degenerate (fallback)
    if(fabs(cam_right.x) < EPS && fabs(cam_right.y) < EPS && fabs(cam_right.z) < EPS) cam_right = v(1,0,0);
    vec3 cam_up = norm(sub(muls(cam_forward, dot(world_up, cam_forward)), world_up)); // not robust but ok
    // simpler approach: choose up manually
    cam_up = v(0,1,0);
    cam_right = norm((vec3){ cam_forward.y*cam_up.z - cam_forward.z*cam_up.y,
                             cam_forward.z*cam_up.x - cam_forward.x*cam_up.z,
                             cam_forward.x*cam_up.y - cam_forward.y*cam_up.x });

    double fov = 60.0 * M_PI / 180.0;
    double aspect = (double)width / (double)height;
    double scale = tan(fov * 0.5);

    // Scene: spheres
    add_sphere(v( 0.0, 0.5, 0.0), 0.8, v(0.8, 0.3, 0.3), 0.05, 0.8, 0.5, 32, 0.25);
    add_sphere(v(-1.7, 0.6, -0.5), 0.6, v(0.3, 0.8, 0.3), 0.05, 0.8, 0.3, 8, 0.1);
    add_sphere(v( 1.6, 0.4, -0.2), 0.5, v(0.3, 0.3, 0.9), 0.05, 0.8, 0.5, 64, 0.5);
    add_sphere(v(0.0, -10004, 0.0), 10000, v(0.9, 0.9, 0.9), 0.2, 0.75, 0.0, 1, 0.0); // ground plane as big sphere


    // Output PPM header (binary P6)
    printf("P6\n%d %d\n255\n", width, height);

    for(int j=0;j<height;j++){
        for(int i=0;i<width;i++){
            // NDC (pixel center)
            double x = (2 * (i + 0.5) / (double)width - 1) * aspect * scale;
            double y = (1 - 2 * (j + 0.5) / (double)height) * scale;

            // camera space to world. For simplicity use basic basis:
            vec3 dir = norm(add(add(muls(cam_right, x), muls(cam_up, y)), cam_forward));
            Ray ray = { cam_pos, dir };
            vec3 col = trace(&ray, max_depth);

            // gamma-correct (simple gamma = 2.2)
            double gamma = 1.0/2.2;
            int r = (int)(255.0 * pow(clamp01(col.x), gamma) + 0.5);
            int g = (int)(255.0 * pow(clamp01(col.y), gamma) + 0.5);
            int b = (int)(255.0 * pow(clamp01(col.z), gamma) + 0.5);

            unsigned char pixel[3];
            pixel[0] = (unsigned char)(r<0?0:(r>255?255:r));
            pixel[1] = (unsigned char)(g<0?0:(g>255?255:g));
            pixel[2] = (unsigned char)(b<0?0:(b>255?255:b));
            fwrite(pixel, 1, 3, stdout);
        }
    }

    return 0;
}
