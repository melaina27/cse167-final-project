#define GLM_FORCE_RADIANS
#define GLM_ENABLE_EXPERIMENTAL
#include "PrimTriangle.h"

#include <glm/glm.hpp>
#include <glm/gtx/string_cast.hpp>
#include <iostream>
#include <cmath>

#include "Intersection.h"
#include "Ray.h"

PrimTriangle::PrimTriangle(std::vector<glm::vec3>& vertices, std::vector<glm::vec3>& normals) {
    this->vertices[0] = vertices[0];
    this->vertices[1] = vertices[1];
    this->vertices[2] = vertices[2];

    this->normals[0] = normals[0];
    this->normals[1] = normals[1];
    this->normals[2] = normals[2];
}

bool PrimTriangle::intersect(const Ray& ray, Intersection& out_hit) const {
    using namespace glm;
    /**
     * NOTE: Ray is already transformed to the Model coordinate space.
     */
    constexpr float kEpsilon = 1e-6f;

    /**
     * TODO(Task 2.2):
     * Implement nearest valid ray-triangle intersection (Moller-Trumbore).
     *
     * Suggested steps:
     * 1) Compute triangle edges.
     * 2) Compute determinant and reject near-parallel rays.
     * 3) Solve barycentric coordinates u, v (inside-triangle checks).
     * 4) Solve t and keep only front-facing hits (t > kEpsilon).
     * 5) Interpolate smooth normal and write `out_hit`.
     *
     * Once valid:
     * out_hit = {t, point, normal, const_cast<PrimTriangle *>(this), nullptr};
     */

    const vec3& v0 = this->vertices[0];
    const vec3& v1 = this->vertices[1];
    const vec3& v2 = this->vertices[2];

    vec3 edge1 = v1 - v0;
    vec3 edge2 = v2 - v0;

    vec3 pvec = cross(ray.dir, edge2);
    float det = dot(edge1, pvec);

    if (std::abs(det) < kEpsilon)
        return false;

    float inv_det = 1.0f / det;

    vec3 tvec = ray.p0 - v0;
    float u = dot(tvec, pvec) * inv_det;
    if (u < 0.0f || u > 1.0f)
        return false;

    vec3 qvec = cross(tvec, edge1);
    float v = dot(ray.dir, qvec) * inv_det;
    if (v < 0.0f || (u + v) > 1.0f)
        return false;

    float t = dot(edge2, qvec) * inv_det;
    if (t <= kEpsilon)
        return false;

    vec3 point = ray.p0 + t * ray.dir;

    float w0 = 1.0f - u - v;
    vec3 normal = normalize(w0 * this->normals[0] + u * this->normals[1] + v * this->normals[2]);

    out_hit = {t, point, normal, const_cast<PrimTriangle *>(this), nullptr};
    return true;  // Return `true` if intersection happened, otherwise return `false`.
}