#include "PrimSphere.h"

#include <iostream>
#include <utility>
#include <cmath>

#include "Intersection.h"
#include "Ray.h"

bool PrimSphere::intersect(const Ray& ray, Intersection& out_hit) const {
    /**
     * NOTE: Ray is already transformed to the Model coordinate space.
     */
    using namespace glm;
    constexpr float kEpsilon = 1e-6f;

    /**
     * TODO(Task 2.1):
     * Implement ray-sphere intersection and write the nearest valid hit to `out_hit`.
     *
     * Suggested steps:
     * 1) Build quadratic coefficients for sphere equation.
     * 2) Compute discriminant and reject invalid cases.
     * 3) Pick nearest positive t (front-facing hit only).
     * 4) Compute hit point and unit normal.
     *
     * Once you compute a valid intersection, populate `out_hit` as:
     * out_hit = {t, point, normal, const_cast<PrimSphere *>(this), nullptr};
     *
     * Note:
     * - Model pointer should remain nullptr here; ModelBase assigns it later.
     * - Only accept intersections with t > kEpsilon.
     */

    // Sphere is centered at origin in model space with radius 1 (see PrimSphere.h).
    // Solve: ||(ray.p0 + t * ray.dir) - center||^2 = radius^2
    vec3 oc = ray.p0 - center;

    float a = dot(ray.dir, ray.dir);
    float b = 2.0f * dot(oc, ray.dir);
    float c = dot(oc, oc) - radius * radius;

    float discriminant = b * b - 4.0f * a * c;
    if (discriminant < 0.0f)
        return false;

    float sqrt_disc = std::sqrt(discriminant);
    float inv_2a = 1.0f / (2.0f * a);

    float t0 = (-b - sqrt_disc) * inv_2a;
    float t1 = (-b + sqrt_disc) * inv_2a;

    float t = t0;
    if (t <= kEpsilon)
        t = t1;
    if (t <= kEpsilon)
        return false;

    vec3 point = ray.p0 + t * ray.dir;
    vec3 normal = normalize(point - center);

    out_hit = {t, point, normal, const_cast<PrimSphere *>(this), nullptr};
    return true;  // Return `true` if intersection happened, otherwise return `false`.
}