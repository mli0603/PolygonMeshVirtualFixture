/*
  Headless benchmark for "Anatomical Mesh-Based Virtual Fixtures for Surgical Robots"
  (Li et al., IROS 2020).  OSRR replication helper, not part of the upstream code.

  It reproduces the controller of simulation/simple_teleop.cpp (upstream "simpleTeleop"
  demo): a 6-DOF point robot with identity Jacobian, mtsVFController in JPOS mode with
    - mtsVFFollow objective (goal = teleoperation command),
    - joint increment limits (0.25 mm / step),
    - mtsVFMesh constraint built from an STL (msh3Mesh, PD-tree, NumTrianglesInNode 5,
      DiagonalDistanceOfNode 5 mm, BoundingDistance 5 mm),
  but replaces the 3D Slicer / OpenIGTLink mouse input by scripted "push into the
  surface and slide along it" trials, and measures
    - penetration: does the robot path ever cross the mesh surface?  (exact
      segment/triangle tests against the mesh; depth = distance to the surface when the
      robot ends up on the inner side),
    - run time of one control cycle (PD-tree search + constraint activation +
      UpdateOptimizer + Solve), as in the paper's run-time experiment (Fig. 7).

  usage: mesh_vf_bench <mesh.stl> <label> <trials> [--skull-to-psm] [--novf] [--seed N]
  prints one line "BENCH {json}" at the end.
*/

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <random>
#include <string>
#include <vector>
#include <algorithm>

#include <cisstCommon/cmnLogger.h>
#include <cisstCommon/cmnUnits.h>
#include <cisstVector.h>
#include <cisstMesh/msh3Mesh.h>
#include <sawConstraintController/mtsVFController.h>
#include <sawConstraintController/mtsVFMesh.h>
#include <sawConstraintController/mtsVFDataBase.h>
#include <sawConstraintController/mtsVFDataJointLimits.h>
#include <sawConstraintController/mtsVFDataMesh.h>

typedef std::chrono::steady_clock clk;

struct Tri { vct3 a, b, c; vct3 lo, hi; };

// Moller-Trumbore segment / triangle intersection (p0 -> p1), returns true if crossing
static bool segTri(const vct3 & p0, const vct3 & p1, const Tri & t)
{
    const double eps = 1e-12;
    vct3 d = p1 - p0;
    vct3 e1 = t.b - t.a, e2 = t.c - t.a;
    vct3 h; h.CrossProductOf(d, e2);
    double a = vctDotProduct(e1, h);
    if (std::fabs(a) < eps) return false;
    double f = 1.0 / a;
    vct3 s = p0 - t.a;
    double u = f * vctDotProduct(s, h);
    if (u < 0.0 || u > 1.0) return false;
    vct3 q; q.CrossProductOf(s, e1);
    double v = f * vctDotProduct(d, q);
    if (v < 0.0 || u + v > 1.0) return false;
    double tt = f * vctDotProduct(e2, q);
    return (tt >= 0.0 && tt <= 1.0);
}

// closest distance point / triangle (Ericson, Real-Time Collision Detection)
static double distPointTri(const vct3 & p, const Tri & t)
{
    vct3 a = t.a, b = t.b, c = t.c;
    vct3 ab = b - a, ac = c - a, ap = p - a;
    double d1 = vctDotProduct(ab, ap), d2 = vctDotProduct(ac, ap);
    if (d1 <= 0 && d2 <= 0) return (p - a).Norm();
    vct3 bp = p - b; double d3 = vctDotProduct(ab, bp), d4 = vctDotProduct(ac, bp);
    if (d3 >= 0 && d4 <= d3) return (p - b).Norm();
    double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) { double v = d1 / (d1 - d3); return (p - (a + ab * v)).Norm(); }
    vct3 cp = p - c; double d5 = vctDotProduct(ab, cp), d6 = vctDotProduct(ac, cp);
    if (d6 >= 0 && d5 <= d6) return (p - c).Norm();
    double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) { double w = d2 / (d2 - d6); return (p - (a + ac * w)).Norm(); }
    double va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) { double w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); return (p - (b + (c - b) * w)).Norm(); }
    double denom = 1.0 / (va + vb + vc); double v = vb * denom, w = vc * denom;
    return (p - (a + ab * v + ac * w)).Norm();
}

static double percentile(std::vector<double> v, double q)
{
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    size_t i = std::min(v.size() - 1, (size_t)(q * (v.size() - 1) + 0.5));
    return v[i];
}

int main(int argc, char ** argv)
{
    if (argc < 4) {
        std::cerr << "usage: " << argv[0] << " mesh.stl label trials [--skull-to-psm] [--novf] [--seed N]" << std::endl;
        return 2;
    }
    const std::string stl = argv[1], label = argv[2];
    const int trials = std::atoi(argv[3]);
    bool skullToPSM = false, useVF = true, trace = false; unsigned seed = 1;
    for (int i = 4; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--skull-to-psm") skullToPSM = true;
        else if (a == "--novf") useVF = false;
        else if (a == "--trace") trace = true;
        else if (a == "--seed" && i + 1 < argc) seed = std::atoi(argv[++i]);
    }
    cmnLogger::SetMask(CMN_LOG_ALLOW_ERRORS);
    cmnLogger::SetMaskDefaultLog(CMN_LOG_ALLOW_ERRORS);

    const int nJ = 6;
    // ---- controller, exactly as simpleTeleop::setupVF() ----
    mtsVFController * controller = new mtsVFController(nJ, mtsVFBase::JPOS);
    prmKinematicsState measKin, goalKin; prmStateJoint measJoint;
    vctDoubleVec q(nJ, 0.0);
    vctDoubleMat J(nJ, nJ, 0.0); for (int i = 0; i < nJ; i++) J[i][i] = 1.0;
    measKin.Name = "MeasuredKinematics"; measKin.Jacobian.SetSize(nJ, nJ); measKin.Jacobian.Assign(J);
    measJoint.SetSize(nJ); measJoint.SetPosition(q); measKin.JointState = &measJoint;
    goalKin.Name = "GoalKinematics";

    mtsVFDataBase teleop; teleop.Name = "Teleop"; teleop.ObjectiveRows = nJ;
    teleop.KinNames.push_back("MeasuredKinematics"); teleop.KinNames.push_back("GoalKinematics");
    controller->AddVFFollow(teleop);

    mtsVFDataJointLimits lim; lim.Name = "Joint Limit"; lim.AbsoluteLimit = false; lim.IneqConstraintRows = 2 * nJ;
    lim.LowerLimits.SetSize(nJ); lim.LowerLimits.Assign(-0.25, -0.25, -0.25, -1.0, -1.0, -1.0).Multiply(1E-3);
    lim.UpperLimits.SetSize(nJ); lim.UpperLimits.Assign(0.25, 0.25, 0.25, 1.0, 1.0, 1.0).Multiply(1E-3);
    lim.KinNames.push_back("MeasuredKinematics");
    controller->AddVFLimits(lim);

    msh3Mesh meshFile(true); // STL in mm -> m
    auto tLoad0 = clk::now();
    if (meshFile.LoadMeshFromSTLFile(stl) == -1) { std::cerr << "cannot load " << stl << std::endl; return 1; }
    mtsVFDataMesh meshData; meshData.Name = "Mesh"; meshData.NumTrianglesInNode = 5;
    meshData.DiagonalDistanceOfNode = 0.005; meshData.BoundingDistance = 0.005; meshData.NumJoints = nJ;
    meshData.KinNames.push_back("MeasuredKinematics");
    mtsVFMesh * vfMesh = new mtsVFMesh(meshData.Name, &meshData, meshFile);
    controller->VFMap.insert(std::pair<std::string, mtsVFMesh*>(meshData.Name, vfMesh));
    if (skullToPSM) {
        // "Skull To PSM" transform of slicer-scene/Demo-Scene.mrml (mm), as sent by Slicer
        vctFrm4x4 f;
        f.Rotation().Assign(-0.969957, 0.173716, -0.17031,
                            -0.0382713, 0.582395, 0.812004,
                             0.240246, 0.794128, -0.55825, VCT_NORMALIZE);
        f.Translation().Assign(276.218, -90.2836, 83.1379).Multiply(cmn_mm / cmn_m);
        vfMesh->TransformMesh(f, meshFile); // also rebuilds the PD tree
    }
    double loadSec = std::chrono::duration<double>(clk::now() - tLoad0).count();
    meshData.Active = useVF;

    // triangle soup (after transform) for independent penetration checks
    const size_t nT = meshFile.NumTriangles();
    std::vector<Tri> tris(nT);
    for (size_t i = 0; i < nT; i++) {
        meshFile.FaceCoords(i, tris[i].a, tris[i].b, tris[i].c);
        for (int k = 0; k < 3; k++) {
            tris[i].lo[k] = std::min(tris[i].a[k], std::min(tris[i].b[k], tris[i].c[k]));
            tris[i].hi[k] = std::max(tris[i].a[k], std::max(tris[i].b[k], tris[i].c[k]));
        }
    }
    std::cout << "[bench] " << label << ": " << nT << " triangles, " << meshFile.NumVertices()
              << " vertices, load+PD-tree " << loadSec << " s, VF " << (useVF ? "ON" : "OFF") << std::endl;

    std::mt19937 rng(seed);
    std::uniform_int_distribution<size_t> pickFace(0, nT - 1);
    std::uniform_real_distribution<double> uni(0.0, 1.0);

    // inside test of the closed mesh: parity of the crossings of a 2 m ray (slightly tilted from +x
    // to avoid hitting edges exactly) restricted to the column of triangles it can reach
    const vct3 RAY_DIR = vct3(1.0, 1.1e-3, 1.7e-3).Normalized();
    auto isInside = [&](const vct3 & p, const std::vector<size_t> & col) {
        int par = 0; vct3 far = p + RAY_DIR * 2.0;
        for (size_t i : col) if (segTri(p, far, tris[i])) par++;
        return (par % 2) == 1;
    };
    const double approach = 3e-3, pushIn = 5e-3, slide = 20e-3;
    const int nPush = 60, nSlide = 160;
    std::vector<double> cycle; cycle.reserve(trials * (nPush + nSlide));
    std::vector<double> activeRows;
    int crossingsRobot = 0, crossingsGoal = 0, trialsPenetrated = 0, solverFail = 0, steps = 0;
    double maxDepth = 0.0, sumFinalDist = 0.0, maxGoalDepth = 0.0;

    for (int tr = 0; tr < trials; tr++) {
        // ---- pick a start: face centroid + 3 mm along the outward normal, verified free ----
        vct3 c, n, start, tang; std::vector<size_t> cand, column;
        for (int attempt = 0; attempt < 1000; attempt++) {
            size_t f = pickFace(rng);
            c = (tris[f].a + tris[f].b + tris[f].c) / 3.0;
            n.CrossProductOf(tris[f].b - tris[f].a, tris[f].c - tris[f].a);
            if (n.Norm() < 1e-15) continue;
            n.NormalizedSelf();
            if (vctDotProduct(n, meshFile.faceNormals[f]) < 0) n.NegationSelf(); // STL normal = outward
            start = c + n * approach;
            // random tangent direction
            vct3 r(uni(rng) - 0.5, uni(rng) - 0.5, uni(rng) - 0.5);
            tang = r - n * vctDotProduct(r, n);
            if (tang.Norm() < 1e-6) continue;
            tang.NormalizedSelf();
            // candidate triangles near the trial region (bbox of all goals, +12 mm)
            vct3 lo, hi;
            vct3 pts[4] = {start, c - n * pushIn, c - n * pushIn + tang * slide, c + tang * slide};
            lo = pts[0]; hi = pts[0];
            for (auto & p : pts) for (int k = 0; k < 3; k++) { lo[k] = std::min(lo[k], p[k]); hi[k] = std::max(hi[k], p[k]); }
            for (int k = 0; k < 3; k++) { lo[k] -= 12e-3; hi[k] += 12e-3; }
            cand.clear();
            for (size_t i = 0; i < nT; i++) {
                bool ov = true;
                for (int k = 0; k < 3; k++) if (tris[i].hi[k] < lo[k] || tris[i].lo[k] > hi[k]) { ov = false; break; }
                if (ov) cand.push_back(i);
            }
            // triangles a ray from the trial region along RAY_DIR can hit (thin column, +5 mm for the tilt)
            column.clear();
            for (size_t i = 0; i < nT; i++) {
                if (tris[i].hi[0] < lo[0] - 1e-3) continue;
                if (tris[i].hi[1] < lo[1] - 5e-3 || tris[i].lo[1] > hi[1] + 5e-3) continue;
                if (tris[i].hi[2] < lo[2] - 5e-3 || tris[i].lo[2] > hi[2] + 5e-3) continue;
                column.push_back(i);
            }
            // start must be in free space: the segment from just above the face to start crosses nothing,
            // and a long ray from start along +n crosses an even number of faces (outside of the closed mesh)
            bool ok = true;
            vct3 p0 = c + n * 1e-5;
            for (size_t i : cand) if (i != f && segTri(p0, start, tris[i])) { ok = false; break; }
            if (!ok) continue;
            int par = 0; vct3 far = start + n * 2.0;
            for (size_t i = 0; i < nT; i++) if (segTri(start, far, tris[i])) par++;
            if (par % 2 != 0) continue;
            // start must be > 1 mm from any other surface
            double dmin = 1e9; for (size_t i : cand) dmin = std::min(dmin, distPointTri(start, tris[i]));
            if (dmin < 1e-3) continue;
            break;
        }

        // reset robot at start
        q.SetAll(0.0); q.Ref(3, 0).Assign(start);
        vct3 prev = start; vct3 prevGoal = start;
        bool inside = false; bool goalInside = false; double trialDepth = 0.0;

        for (int k = 0; k < nPush + nSlide; k++) {
            vct3 goal = c - n * pushIn;
            if (k >= nPush) goal += tang * (slide * (k - nPush + 1) / nSlide);
            goalKin.Frame.Translation().Assign(goal);

            auto t0 = clk::now();
            // simpleTeleop::updateOptimizerKinematics + solve
            vctFrm4x4 frm; frm.Translation().Assign(q.Ref(3, 0));
            measKin.Frame.FromNormalized(frm);
            measKin.Jacobian.Assign(J);
            measKin.JointState->SetPosition(q);
            controller->SetKinematics(measKin);
            controller->SetKinematics(goalKin);
            controller->UpdateOptimizer(0.02);
            vctDoubleVec dq;
            nmrConstraintOptimizer::STATUS st = controller->Solve(dq);
            double dt = std::chrono::duration<double>(clk::now() - t0).count();
            cycle.push_back(dt);
            activeRows.push_back(meshData.IneqConstraintRows);
            steps++;
            if (st == nmrConstraintOptimizer::STATUS::NMR_OK) q += dq.Ref(6, 0);
            else solverFail++;

            vct3 cur(q.Ref(3, 0));
            // independent penetration check: is the tool tip (resp. goal) inside the closed mesh?
            inside = isInside(cur, column);
            goalInside = isInside(goal, column);
            if (inside) crossingsRobot++;   // = steps with the tip inside the bone
            if (goalInside) crossingsGoal++; // = steps with the goal inside the bone
            if (inside) {
                double d = 1e9; for (size_t i : cand) d = std::min(d, distPointTri(cur, tris[i]));
                trialDepth = std::max(trialDepth, d);
            }
            if (goalInside) {
                double d = 1e9; for (size_t i : cand) d = std::min(d, distPointTri(goal, tris[i]));
                maxGoalDepth = std::max(maxGoalDepth, d);
            }
            if (trace) std::printf("TRACE tr %d k %d st %d rows %d h_face %.4f mm inside %d goal_h %.3f dq %.4f depth %.4f\n", tr, k, (int)st,
                                   (int)meshData.IneqConstraintRows, vctDotProduct(cur - c, n) * 1e3, (int)inside,
                                   vctDotProduct(goal - c, n) * 1e3, (cur - prev).Norm() * 1e3, trialDepth * 1e3);
            prev = cur; prevGoal = goal;
        }
        double dEnd = 1e9; vct3 cur(q.Ref(3, 0));
        for (size_t i : cand) dEnd = std::min(dEnd, distPointTri(cur, tris[i]));
        sumFinalDist += dEnd;
        if (trace || trialDepth > 1e-5)
            std::printf("TRIAL %d depth_mm %.4f final_dist_mm %.4f start %s n %s\n", tr, trialDepth * 1e3, dEnd * 1e3,
                        (start * 1e3).ToString().c_str(), n.ToString().c_str());
        if (trialDepth > 1e-5) trialsPenetrated++; // > 0.01 mm (tolerance for riding on the surface)
        maxDepth = std::max(maxDepth, trialDepth);
    }

    double mean = 0; for (double d : cycle) mean += d; mean /= std::max<size_t>(1, cycle.size());
    double meanRows = 0, maxRows = 0; for (double r : activeRows) { meanRows += r; maxRows = std::max(maxRows, r); }
    meanRows /= std::max<size_t>(1, activeRows.size());
    std::printf("BENCH {\"label\": \"%s\", \"vf\": %s, \"triangles\": %zu, \"vertices\": %zu, \"trials\": %d, \"steps\": %d, "
                "\"solver_fail\": %d, \"steps_goal_inside\": %d, \"max_goal_depth_mm\": %.3f, "
                "\"steps_tip_inside\": %d, \"trials_penetrated\": %d, \"max_penetration_mm\": %.5f, "
                "\"mean_final_dist_to_surface_mm\": %.4f, \"mean_active_constraints\": %.2f, \"max_active_constraints\": %.0f, "
                "\"cycle_mean_us\": %.1f, \"cycle_median_us\": %.1f, \"cycle_p99_us\": %.1f, \"freq_mean_hz\": %.0f, \"load_s\": %.2f}\n",
                label.c_str(), useVF ? "true" : "false", nT, meshFile.NumVertices(), trials, steps, solverFail,
                crossingsGoal, maxGoalDepth * 1e3, crossingsRobot, trialsPenetrated, maxDepth * 1e3,
                sumFinalDist / trials * 1e3, meanRows, maxRows,
                mean * 1e6, percentile(cycle, 0.5) * 1e6, percentile(cycle, 0.99) * 1e6, 1.0 / mean, loadSec);
    return 0;
}
