#include <BeamAdapter/component/mapping/MultiAdaptiveBeamMapping.h>
#include <BeamAdapter/component/controller/InterventionalRadiologyController.h>
#include <sofa/core/ObjectFactory.h>
#include <sofa/simulation/AnimateBeginEvent.h>
#include <sofa/defaulttype/RigidTypes.h>
#include <sofa/defaulttype/VecTypes.h>
#include <sofa/component/collision/geometry/SphereModel.h>
#include <sofa/core/objectmodel/BaseData.h>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <string>

namespace diag
{

using MultiBeamMap = sofa::component::mapping::MultiAdaptiveBeamMapping<
    sofa::defaulttype::Rigid3Types, sofa::defaulttype::Vec3Types>;

/**
 * 只读诊断导出：不改变 MultiAdaptiveBeamMapping 的行为，只在每个
 * AnimateBegin 之后把 C++ 内部的实际映射状态复制到 Data 字段。
 *
 * 用途：为 Python 半径更新提供真实 xPointList / idInstrument / xtip /
 * nodeCurvAbs / activatedPoints，避免用 Python 重建算法“自证”。
 */
class DiagMultiAdaptiveBeamMapping : public MultiBeamMap
{
public:
    SOFA_CLASS(DiagMultiAdaptiveBeamMapping, MultiBeamMap);

    using Real = typename MultiBeamMap::Real;
    using SphereType = sofa::component::collision::geometry::SphereCollisionModel<
        sofa::defaulttype::Vec3Types>;

    sofa::core::objectmodel::Data<sofa::type::vector<Real>> d_xPointListOut;
    sofa::core::objectmodel::Data<sofa::type::vector<int>> d_idInstrumentOut;
    sofa::core::objectmodel::Data<sofa::type::vector<Real>> d_xtipOut;
    sofa::core::objectmodel::Data<sofa::type::vector<Real>> d_nodeCurvAbsOut;
    sofa::core::objectmodel::Data<sofa::type::vector<bool>> d_activatedPointsOut;

    // 半径更新输入（由 Python 场景在 reset 后设置一次）
    sofa::core::objectmodel::Data<sofa::type::vector<Real>> d_profileLength;
    sofa::core::objectmodel::Data<sofa::type::vector<Real>> d_profileStraight;
    sofa::core::objectmodel::Data<sofa::type::vector<Real>> d_profileRadius;
    sofa::core::objectmodel::Data<sofa::type::vector<Real>> d_profileRadiusTip;
    sofa::core::objectmodel::Data<bool> d_enableRadiusUpdate;
    sofa::core::objectmodel::Data<bool> d_updateOk;
    sofa::core::objectmodel::Data<std::string> d_updateError;
    sofa::core::objectmodel::Data<int> d_nActivePoints;
    sofa::core::objectmodel::Data<int> d_nInactivePoints;
    sofa::core::objectmodel::Data<int> d_firstActiveIndex;

    SphereType* m_sphere = nullptr;

    DiagMultiAdaptiveBeamMapping()
        : d_xPointListOut(this->initData(&d_xPointListOut, "xPointListOut",
              "actual local material coordinate of each collision point")),
          d_idInstrumentOut(this->initData(&d_idInstrumentOut, "idInstrumentOut",
              "actual instrument id of each collision point")),
          d_xtipOut(this->initData(&d_xtipOut, "xtipOut",
              "controller xtip at the time of mapping update")),
          d_nodeCurvAbsOut(this->initData(&d_nodeCurvAbsOut, "nodeCurvAbsOut",
              "controller m_nodeCurvAbs at the time of mapping update")),
          d_activatedPointsOut(this->initData(&d_activatedPointsOut, "activatedPointsOut",
              "controller m_activatedPointsBuf")),
          d_profileLength(this->initData(&d_profileLength, "profileLength",
              "per-instrument rest length (mm)")),
          d_profileStraight(this->initData(&d_profileStraight, "profileStraight",
              "per-instrument straight length (mm)")),
          d_profileRadius(this->initData(&d_profileRadius, "profileRadius",
              "per-instrument straight-section outer radius (mm)")),
          d_profileRadiusTip(this->initData(&d_profileRadiusTip, "profileRadiusTip",
              "per-instrument tip-section outer radius (mm)")),
          d_enableRadiusUpdate(this->initData(&d_enableRadiusUpdate, true,
              "enableRadiusUpdate", "update sibling SphereCollisionModel listRadius")),
          d_updateOk(this->initData(&d_updateOk, false, "updateOk",
              "last radius update succeeded")),
          d_updateError(this->initData(&d_updateError, std::string(), "updateError",
              "last radius update error")),
          d_nActivePoints(this->initData(&d_nActivePoints, 0, "nActivePoints",
              "number of activated collision points")),
          d_nInactivePoints(this->initData(&d_nInactivePoints, 0, "nInactivePoints",
              "number of inactive/coincident collision points")),
          d_firstActiveIndex(this->initData(&d_firstActiveIndex, -1, "firstActiveIndex",
              "first active collision point index"))
    {
    }

    void setSphereActive(bool value)
    {
        if (m_sphere == nullptr)
            return;
        if (auto* active = m_sphere->findData("active"))
            active->read(value ? "1" : "0");
    }

    void failUpdate(const std::string& msg)
    {
        d_updateOk.setValue(false);
        d_updateError.setValue(msg);
        setSphereActive(false);  // 禁止继续使用过期/未知半径
    }

    void updateSphereRadii()
    {
        if (!d_enableRadiusUpdate.getValue())
            return;
        if (m_sphere == nullptr)
        {
            this->getContext()->get(m_sphere, sofa::core::objectmodel::BaseContext::Local);
            if (m_sphere == nullptr)
            {
                failUpdate("SphereCollisionModel not found in local context");
                return;
            }
        }
        const auto& lengths = d_profileLength.getValue();
        const auto& straights = d_profileStraight.getValue();
        const auto& radii = d_profileRadius.getValue();
        const auto& radiiTip = d_profileRadiusTip.getValue();
        if (lengths.empty() || this->m_ircontroller == nullptr)
        {
            failUpdate("empty profile or null controller");
            return;
        }
        if (straights.size() != lengths.size() || radii.size() != lengths.size()
            || radiiTip.size() != lengths.size())
        {
            failUpdate("profile array length mismatch");
            return;
        }
        const auto& xtips = this->m_ircontroller->d_xTip.getValue();
        if (xtips.size() != lengths.size())
        {
            failUpdate("xtip length != profile length");
            return;
        }
        const size_t n = this->_xPointList.size();
        if (n != this->_idm_instrumentList.size())
        {
            failUpdate("xPointList length != idInstrument length");
            return;
        }
        sofa::type::vector<Real> out(n, 0.0);
        for (size_t i = 0; i < n; ++i)
        {
            int id = this->_idm_instrumentList[i];
            if (id < 0 || id >= static_cast<int>(lengths.size()))
            {
                failUpdate("instrument id out of range");
                return;
            }
            const Real local = this->_xPointList[i];
            const Real global = local + (xtips[id] - lengths[id]);
            Real best = 0.0;
            bool found = false;
            for (size_t j = 0; j < lengths.size(); ++j)
            {
                const Real xb = xtips[j] - lengths[j];
                if (global >= xb - 1e-9 && global <= xtips[j] + 1e-9)
                {
                    const Real lj = global - xb;
                    const Real r = (lj > straights[j]) ? radiiTip[j] : radii[j];
                    if (!found || r > best)
                    {
                        best = r;
                        found = true;
                    }
                }
            }
            if (!found)
            {
                best = (local > straights[id]) ? radiiTip[id] : radii[id];
            }
            out[i] = best;
        }
        // 安装版的 C++ 头文件与二进制 Data 名不完全一致：用 BaseData::read
        // 按 "r0 r1 ..." 写 listRadius，避免依赖头文件中的 Data 声明。
        sofa::core::objectmodel::BaseData* listRadius = m_sphere->findData("listRadius");
        if (listRadius == nullptr)
        {
            failUpdate("listRadius Data not found on SphereCollisionModel");
            return;
        }
        std::ostringstream oss;
        for (size_t i = 0; i < n; ++i)
            oss << out[i] << " ";
        listRadius->read(oss.str());

        // 回读验证实际生效；安装版 getR() 返回的是标量 radius，不是逐球
        // listRadius，因此用 listRadius Data 的字符串回读。
        std::istringstream check(listRadius->getValueString());
        size_t count = 0;
        Real value = 0.0;
        while (check >> value)
        {
            if (count >= n || std::abs(value - out[count]) > 1e-9)
            {
                failUpdate("listRadius readback value mismatch");
                return;
            }
            ++count;
        }
        if (count != n)
        {
            failUpdate("listRadius readback size mismatch");
            return;
        }

        // 激活状态诊断：非活动球不做自动过滤，只暴露数量/首个索引；
        // 运行时实验会检查接触元素是否包含非活动点。
        const auto& activated = this->m_ircontroller->m_activatedPointsBuf;
        int nActive = 0, firstActive = -1;
        if (activated.size() == n)
        {
            for (size_t i = 0; i < n; ++i)
            {
                if (activated[i])
                {
                    ++nActive;
                    if (firstActive < 0)
                        firstActive = static_cast<int>(i);
                }
            }
        }
        d_nActivePoints.setValue(nActive);
        d_firstActiveIndex.setValue(firstActive);
        d_nInactivePoints.setValue(static_cast<int>(n) - nActive);
        d_updateOk.setValue(true);
        d_updateError.setValue(std::string());
        // 不要在每个子步重复 setActive(true)：安装版 CollisionModel 的
        // active 切换可能影响 Triangle-Sphere 通道注册。默认 active=true；
        // 只在 failUpdate 时置 false。
    }

    void handleEvent(sofa::core::objectmodel::Event* e) override
    {
        MultiBeamMap::handleEvent(e);
        if (sofa::simulation::AnimateBeginEvent::checkEventType(e))
        {
            d_xPointListOut.setValue(this->_xPointList);
            d_idInstrumentOut.setValue(this->_idm_instrumentList);
            if (this->m_ircontroller != nullptr)
            {
                d_xtipOut.setValue(this->m_ircontroller->d_xTip.getValue());
                d_nodeCurvAbsOut.setValue(this->m_ircontroller->getCurrentCurvAbscisses());
                d_activatedPointsOut.setValue(this->m_ircontroller->m_activatedPointsBuf);
            }
            // 关键：在碰撞检测前，用实际映射数据更新球半径。
            updateSphereRadii();
        }
    }
};

} // namespace diag

int DiagMultiAdaptiveBeamMappingClass =
    sofa::core::RegisterObject("Diagnostic export of MultiAdaptiveBeamMapping")
        .add<diag::DiagMultiAdaptiveBeamMapping>()
        .addLicense("LGPL")
        .addAuthor("device_collision_resolution_v2 diagnostics");

extern "C" {

void initExternalModule() {}

const char* getModuleName() { return "DiagBeamMapping"; }
const char* getModuleVersion() { return "0.1"; }
const char* getModuleLicense() { return "LGPL"; }
const char* getModuleDescription() {
    return "Read-only diagnostic export for BeamAdapter MultiAdaptiveBeamMapping";
}
const char* getModuleComponentList() { return "DiagMultiAdaptiveBeamMapping"; }
bool moduleIsInitialized() { return true; }

}
