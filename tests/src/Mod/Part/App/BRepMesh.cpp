// SPDX-License-Identifier: LGPL-2.1-or-later

#include <gtest/gtest.h>

#include <algorithm>
#include <iterator>
#include <set>
#include <vector>

#include "Mod/Part/App/BRepMesh.h"

// NOLINTBEGIN
class BRepMeshTest: public ::testing::Test
{
protected:
    void SetUp() override
    {}

    void TearDown() override
    {}

    std::vector<Part::BRepMesh::Domain> getNoDomains() const
    {
        std::vector<Part::BRepMesh::Domain> domains;
        return domains;
    }

    std::vector<Part::BRepMesh::Domain> getEmptyDomains() const
    {
        Part::BRepMesh::Domain domain;
        std::vector<Part::BRepMesh::Domain> domains;
        domains.push_back(domain);
        domains.push_back(domain);
        return domains;
    }

    std::vector<Part::BRepMesh::Domain> getConnectedDomains() const
    {
        Part::BRepMesh::Domain domain1;
        domain1.points.emplace_back(0, 0, 0);
        domain1.points.emplace_back(10, 0, 0);
        domain1.points.emplace_back(10, 10, 0);
        domain1.points.emplace_back(0, 10, 0);

        {
            Part::BRepMesh::Facet f1;
            f1.I1 = 0;
            f1.I2 = 1;
            f1.I3 = 2;
            domain1.facets.emplace_back(f1);
        }
        {
            Part::BRepMesh::Facet f2;
            f2.I1 = 0;
            f2.I2 = 2;
            f2.I3 = 3;
            domain1.facets.emplace_back(f2);
        }

        Part::BRepMesh::Domain domain2;
        domain2.points.emplace_back(0, 0, 0);
        domain2.points.emplace_back(0, 10, 0);
        domain2.points.emplace_back(0, 10, 10);
        domain2.points.emplace_back(0, 0, 10);

        {
            Part::BRepMesh::Facet f1;
            f1.I1 = 0;
            f1.I2 = 1;
            f1.I3 = 2;
            domain2.facets.emplace_back(f1);
        }
        {
            Part::BRepMesh::Facet f2;
            f2.I1 = 0;
            f2.I2 = 2;
            f2.I3 = 3;
            domain2.facets.emplace_back(f2);
        }

        std::vector<Part::BRepMesh::Domain> domains;
        domains.push_back(domain1);
        domains.push_back(domain2);
        return domains;
    }

    std::vector<Part::BRepMesh::Domain> getUnconnectedDomains() const
    {
        double eps = 1.0e-10;
        Part::BRepMesh::Domain domain1;
        domain1.points.emplace_back(eps, eps, eps);
        domain1.points.emplace_back(10, 0, 0);
        domain1.points.emplace_back(10, 10, 0);
        domain1.points.emplace_back(eps, 10, eps);

        {
            Part::BRepMesh::Facet f1;
            f1.I1 = 0;
            f1.I2 = 1;
            f1.I3 = 2;
            domain1.facets.emplace_back(f1);
        }
        {
            Part::BRepMesh::Facet f2;
            f2.I1 = 0;
            f2.I2 = 2;
            f2.I3 = 3;
            domain1.facets.emplace_back(f2);
        }

        Part::BRepMesh::Domain domain2;
        domain2.points.emplace_back(0, 0, 0);
        domain2.points.emplace_back(0, 10, 0);
        domain2.points.emplace_back(0, 10, 10);
        domain2.points.emplace_back(0, 0, 10);

        {
            Part::BRepMesh::Facet f1;
            f1.I1 = 0;
            f1.I2 = 1;
            f1.I3 = 2;
            domain2.facets.emplace_back(f1);
        }
        {
            Part::BRepMesh::Facet f2;
            f2.I1 = 0;
            f2.I2 = 2;
            f2.I3 = 3;
            domain2.facets.emplace_back(f2);
        }

        std::vector<Part::BRepMesh::Domain> domains;
        domains.push_back(domain1);
        domains.push_back(domain2);
        return domains;
    }

    // A domain with a sliver triangle whose first two corners are distinct but closer together
    // than Precision::Confusion() -- the shape a fillet run-out or a cone apex tessellates into.
    // Welding those two corners turns the triangle into a zero-area facet.
    std::vector<Part::BRepMesh::Domain> getDomainWithSliverFacet() const
    {
        const double eps = 1.0e-10;

        Part::BRepMesh::Domain domain;
        domain.points.emplace_back(0, 0, 0);
        domain.points.emplace_back(eps, eps, 0);
        domain.points.emplace_back(10, 0, 0);
        domain.points.emplace_back(10, 10, 0);

        {
            // degenerates once points 0 and 1 are welded
            Part::BRepMesh::Facet f1;
            f1.I1 = 0;
            f1.I2 = 1;
            f1.I3 = 2;
            domain.facets.emplace_back(f1);
        }
        {
            Part::BRepMesh::Facet f2;
            f2.I1 = 0;
            f2.I2 = 2;
            f2.I3 = 3;
            domain.facets.emplace_back(f2);
        }

        std::vector<Part::BRepMesh::Domain> domains;
        domains.push_back(domain);
        return domains;
    }

    // Three points A, B, C with tol = Precision::Confusion() = 1e-7 such that A and C are the
    // same point within the tolerance, while the tolerant "less than" that used to drive the
    // merge orders them A < B < C:
    //   A < B  because |A.x - B.x| < tol, so the comparison falls through to y and 0 < 5
    //   B < C  because |B.x - C.x| > tol and B.x < C.x
    //   A == C because every coordinate is within tol
    // Sorting therefore parks B between the two duplicates and std::adjacent_find never sees
    // them next to each other -- the classic symptom of a comparator that is not a strict weak
    // ordering.
    std::vector<Part::BRepMesh::Domain> getDomainWithNonAdjacentDuplicates() const
    {
        Part::BRepMesh::Domain domain;
        domain.points.emplace_back(0.0, 0.0, 0.0);      // A
        domain.points.emplace_back(-0.2e-7, 5.0, 0.0);  // B
        domain.points.emplace_back(0.9e-7, 0.0, 0.0);   // C, same as A within the tolerance
        domain.points.emplace_back(10.0, 0.0, 0.0);
        domain.points.emplace_back(10.0, 5.0, 0.0);

        {
            Part::BRepMesh::Facet f1;
            f1.I1 = 0;  // A
            f1.I2 = 1;  // B
            f1.I3 = 3;
            domain.facets.emplace_back(f1);
        }
        {
            Part::BRepMesh::Facet f2;
            f2.I1 = 2;  // C
            f2.I2 = 3;
            f2.I3 = 4;
            domain.facets.emplace_back(f2);
        }

        std::vector<Part::BRepMesh::Domain> domains;
        domains.push_back(domain);
        return domains;
    }
};

TEST_F(BRepMeshTest, testNoDomains)
{
    std::vector<Base::Vector3d> points;
    std::vector<Part::BRepMesh::Facet> faces;
    Part::BRepMesh brepMesh;
    brepMesh.getFacesFromDomains(getNoDomains(), points, faces);

    EXPECT_TRUE(points.empty());
    EXPECT_TRUE(faces.empty());
}

TEST_F(BRepMeshTest, testEmptyDomains)
{
    std::vector<Base::Vector3d> points;
    std::vector<Part::BRepMesh::Facet> faces;
    Part::BRepMesh brepMesh;
    brepMesh.getFacesFromDomains(getEmptyDomains(), points, faces);

    EXPECT_TRUE(points.empty());
    EXPECT_TRUE(faces.empty());
}

TEST_F(BRepMeshTest, testConnectedDomains)
{
    std::vector<Base::Vector3d> points;
    std::vector<Part::BRepMesh::Facet> faces;
    Part::BRepMesh brepMesh;
    brepMesh.getFacesFromDomains(getConnectedDomains(), points, faces);

    EXPECT_EQ(points.size(), 6);
    EXPECT_EQ(faces.size(), 4);
}

TEST_F(BRepMeshTest, testUnconnectedDomains)
{
    std::vector<Base::Vector3d> points;
    std::vector<Part::BRepMesh::Facet> faces;
    Part::BRepMesh brepMesh;
    brepMesh.getFacesFromDomains(getUnconnectedDomains(), points, faces);

    EXPECT_EQ(points.size(), 6);
    EXPECT_EQ(faces.size(), 4);
}

TEST_F(BRepMeshTest, testSliverFacetIsRemovedWhenItsCornersAreWelded)
{
    std::vector<Base::Vector3d> points;
    std::vector<Part::BRepMesh::Facet> faces;
    Part::BRepMesh brepMesh;
    brepMesh.getFacesFromDomains(getDomainWithSliverFacet(), points, faces);

    // the two near-coincident corners must be welded into one point ...
    EXPECT_EQ(points.size(), 3);
    // ... and the facet they degenerate must not be handed out
    EXPECT_EQ(faces.size(), 1);

    for (const auto& face : faces) {
        EXPECT_NE(face.I1, face.I2);
        EXPECT_NE(face.I2, face.I3);
        EXPECT_NE(face.I3, face.I1);
    }

    // every index must still address a real point
    for (const auto& face : faces) {
        EXPECT_GE(face.I1, 0);
        EXPECT_GE(face.I2, 0);
        EXPECT_GE(face.I3, 0);
        EXPECT_LT(static_cast<std::size_t>(face.I1), points.size());
        EXPECT_LT(static_cast<std::size_t>(face.I2), points.size());
        EXPECT_LT(static_cast<std::size_t>(face.I3), points.size());
    }
}
TEST_F(BRepMeshTest, testDuplicatesAreMergedRegardlessOfOrder)
{
    std::vector<Base::Vector3d> points;
    std::vector<Part::BRepMesh::Facet> faces;
    Part::BRepMesh brepMesh;
    brepMesh.getFacesFromDomains(getDomainWithNonAdjacentDuplicates(), points, faces);

    // A and C must be welded into a single point, leaving 4 of the original 5.
    EXPECT_EQ(points.size(), 4);
    EXPECT_EQ(faces.size(), 2);

    // and the two facets must actually share that point now
    std::set<int> first {faces[0].I1, faces[0].I2, faces[0].I3};
    std::set<int> second {faces[1].I1, faces[1].I2, faces[1].I3};
    std::vector<int> shared;
    std::set_intersection(
        first.begin(),
        first.end(),
        second.begin(),
        second.end(),
        std::back_inserter(shared)
    );
    EXPECT_EQ(shared.size(), 2);
}
// NOLINTEND
