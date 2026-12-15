#include "ContactsFrictionPointConstraint.hpp"

#include <cmath>
#include <Eigen/Geometry>

namespace wbc {

void ContactsFrictionPointConstraint::update(RobotModelPtr robot_model){

    const auto& contacts = robot_model->getContacts();

    uint nj = robot_model->nj();
    uint na = robot_model->na();
    uint nc = contacts.size();
    uint nac = robot_model->nac();

    uint nv = reduced ? nj + 3*nc : nj + na + 3*nc;

    const uint row_skip = 4;
    const uint col_skip = 3;

    A_mtx.resize(nac*row_skip, nv);
    lb_vec.resize(nac*row_skip);
    ub_vec.resize(nac*row_skip);

    A_mtx.setZero();
    ub_vec.setZero();
    lb_vec.setZero();

    uint start_idx = reduced ? nj : nj + na;
    uint idx = 0;
    for(uint i = 0; i < contacts.size(); i++){

        if(contacts[i].active){
            double mu = contacts[i].mu;

            // Align linear friction pyramid with each contact's world-frame surface normal.
            Eigen::Vector3d n = contacts[i].normal;
            const double n_norm = n.norm();
            if(!n.allFinite() || n_norm < 1e-6){
                n = Eigen::Vector3d::UnitZ();
            } else {
                n /= n_norm;
                if(n.z() < 0.0){
                    n = -n;
                }
            }
            // Deterministic right-handed basis (t1, t2, n) reducing identically to (ex, ey, ez) when n == UnitZ.
            const Eigen::Vector3d ref = (std::abs(n.x()) < 0.9) ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
            const Eigen::Vector3d t2 = n.cross(ref).normalized();
            const Eigen::Vector3d t1 = t2.cross(n).normalized();

            Eigen::Matrix<double, row_skip, col_skip> a;
            a.row(0) = (t1 - mu * n).transpose();
            a.row(1) = (t2 - mu * n).transpose();
            a.row(2) = (t1 + mu * n).transpose();
            a.row(3) = (t2 + mu * n).transpose();

            Eigen::VectorXd lb(row_skip), ub(row_skip);
            lb << -1e5,-1e5,0,0;
            ub << 0,0,1e5,1e5;

            lb_vec.segment(idx*row_skip,row_skip) = lb;
            ub_vec.segment(idx*row_skip,row_skip) = ub;
            A_mtx.block<row_skip,col_skip>(idx*row_skip,start_idx+i*3) = a;
            idx++;
        }
    }
}

}
