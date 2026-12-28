// Clean open-source Eclipse CycloneDDS v0.10.2 CDR type-property descriptors for
// the 5 BSD-3-Clause unitree_hg IDL message types (MotorCmd_, LowCmd_, IMUState_,
// MotorState_, LowState_), avoiding any linkage against closed-source libunitree_sdk2.a.

#include "unitree/idl/hg/IMUState_.hpp"
#include "unitree/idl/hg/LowCmd_.hpp"
#include "unitree/idl/hg/LowState_.hpp"
#include "unitree/idl/hg/MotorCmd_.hpp"
#include "unitree/idl/hg/MotorState_.hpp"

namespace org {
namespace eclipse {
namespace cyclonedds {
namespace core {
namespace cdr {

template <>
propvec& get_type_props<::unitree_hg::msg::dds_::MotorCmd_>() {
    static thread_local std::mutex mtx;
    static thread_local propvec props;
    static thread_local entity_properties_t* props_end = nullptr;
    static thread_local std::atomic_bool initialized{false};
    key_endpoint keylist;
    if (initialized.load(std::memory_order_relaxed)) {
        auto ptr = props.data();
        while (ptr < props_end) {
            (ptr++)->is_present = false;
        }
        return props;
    }
    std::lock_guard<std::mutex> lock(mtx);
    if (initialized.load(std::memory_order_relaxed)) {
        auto ptr = props.data();
        while (ptr < props_end) {
            (ptr++)->is_present = false;
        }
        return props;
    }
    props.clear();

    props.push_back(entity_properties_t(0, 0, false, bb_unset, extensibility::ext_final));
    props.push_back(entity_properties_t(1, 0, false, get_bit_bound<uint8_t>(), extensibility::ext_final, false));   // mode
    props.push_back(entity_properties_t(1, 1, false, get_bit_bound<float>(), extensibility::ext_final, false));     // q
    props.push_back(entity_properties_t(1, 2, false, get_bit_bound<float>(), extensibility::ext_final, false));     // dq
    props.push_back(entity_properties_t(1, 3, false, get_bit_bound<float>(), extensibility::ext_final, false));     // tau
    props.push_back(entity_properties_t(1, 4, false, get_bit_bound<float>(), extensibility::ext_final, false));     // kp
    props.push_back(entity_properties_t(1, 5, false, get_bit_bound<float>(), extensibility::ext_final, false));     // kd
    props.push_back(entity_properties_t(1, 6, false, get_bit_bound<uint32_t>(), extensibility::ext_final, false));  // reserve

    entity_properties_t::finish(props, keylist);
    props_end = props.data() + props.size();
    initialized.store(true, std::memory_order_release);
    return props;
}

template <>
propvec& get_type_props<::unitree_hg::msg::dds_::LowCmd_>() {
    static thread_local std::mutex mtx;
    static thread_local propvec props;
    static thread_local entity_properties_t* props_end = nullptr;
    static thread_local std::atomic_bool initialized{false};
    key_endpoint keylist;
    if (initialized.load(std::memory_order_relaxed)) {
        auto ptr = props.data();
        while (ptr < props_end) {
            (ptr++)->is_present = false;
        }
        return props;
    }
    std::lock_guard<std::mutex> lock(mtx);
    if (initialized.load(std::memory_order_relaxed)) {
        auto ptr = props.data();
        while (ptr < props_end) {
            (ptr++)->is_present = false;
        }
        return props;
    }
    props.clear();

    props.push_back(entity_properties_t(0, 0, false, bb_unset, extensibility::ext_final));
    props.push_back(entity_properties_t(1, 0, false, get_bit_bound<uint8_t>(), extensibility::ext_final, false));   // mode_pr
    props.push_back(entity_properties_t(1, 1, false, get_bit_bound<uint8_t>(), extensibility::ext_final, false));   // mode_machine
    props.push_back(entity_properties_t(1, 2, false, bb_unset, extensibility::ext_final, false));                   // motor_cmd[35]
    entity_properties_t::append_struct_contents(props, get_type_props<::unitree_hg::msg::dds_::MotorCmd_>());
    props.push_back(entity_properties_t(1, 3, false, bb_unset, extensibility::ext_final, false));                   // reserve[4]
    props.push_back(entity_properties_t(1, 4, false, get_bit_bound<uint32_t>(), extensibility::ext_final, false));  // crc

    entity_properties_t::finish(props, keylist);
    props_end = props.data() + props.size();
    initialized.store(true, std::memory_order_release);
    return props;
}

template <>
propvec& get_type_props<::unitree_hg::msg::dds_::IMUState_>() {
    static thread_local std::mutex mtx;
    static thread_local propvec props;
    static thread_local entity_properties_t* props_end = nullptr;
    static thread_local std::atomic_bool initialized{false};
    key_endpoint keylist;
    if (initialized.load(std::memory_order_relaxed)) {
        auto ptr = props.data();
        while (ptr < props_end) {
            (ptr++)->is_present = false;
        }
        return props;
    }
    std::lock_guard<std::mutex> lock(mtx);
    if (initialized.load(std::memory_order_relaxed)) {
        auto ptr = props.data();
        while (ptr < props_end) {
            (ptr++)->is_present = false;
        }
        return props;
    }
    props.clear();

    props.push_back(entity_properties_t(0, 0, false, bb_unset, extensibility::ext_final));
    props.push_back(entity_properties_t(1, 0, false, bb_unset, extensibility::ext_final, false));                  // quaternion[4]
    props.push_back(entity_properties_t(1, 1, false, bb_unset, extensibility::ext_final, false));                  // gyroscope[3]
    props.push_back(entity_properties_t(1, 2, false, bb_unset, extensibility::ext_final, false));                  // accelerometer[3]
    props.push_back(entity_properties_t(1, 3, false, bb_unset, extensibility::ext_final, false));                  // rpy[3]
    props.push_back(entity_properties_t(1, 4, false, get_bit_bound<int16_t>(), extensibility::ext_final, false));  // temperature

    entity_properties_t::finish(props, keylist);
    props_end = props.data() + props.size();
    initialized.store(true, std::memory_order_release);
    return props;
}

template <>
propvec& get_type_props<::unitree_hg::msg::dds_::MotorState_>() {
    static thread_local std::mutex mtx;
    static thread_local propvec props;
    static thread_local entity_properties_t* props_end = nullptr;
    static thread_local std::atomic_bool initialized{false};
    key_endpoint keylist;
    if (initialized.load(std::memory_order_relaxed)) {
        auto ptr = props.data();
        while (ptr < props_end) {
            (ptr++)->is_present = false;
        }
        return props;
    }
    std::lock_guard<std::mutex> lock(mtx);
    if (initialized.load(std::memory_order_relaxed)) {
        auto ptr = props.data();
        while (ptr < props_end) {
            (ptr++)->is_present = false;
        }
        return props;
    }
    props.clear();

    props.push_back(entity_properties_t(0, 0, false, bb_unset, extensibility::ext_final));
    props.push_back(entity_properties_t(1, 0, false, get_bit_bound<uint8_t>(), extensibility::ext_final, false));   // mode
    props.push_back(entity_properties_t(1, 1, false, get_bit_bound<float>(), extensibility::ext_final, false));     // q
    props.push_back(entity_properties_t(1, 2, false, get_bit_bound<float>(), extensibility::ext_final, false));     // dq
    props.push_back(entity_properties_t(1, 3, false, get_bit_bound<float>(), extensibility::ext_final, false));     // ddq
    props.push_back(entity_properties_t(1, 4, false, get_bit_bound<float>(), extensibility::ext_final, false));     // tau_est
    props.push_back(entity_properties_t(1, 5, false, bb_unset, extensibility::ext_final, false));                   // temperature[2]
    props.push_back(entity_properties_t(1, 6, false, get_bit_bound<float>(), extensibility::ext_final, false));     // vol
    props.push_back(entity_properties_t(1, 7, false, bb_unset, extensibility::ext_final, false));                   // sensor[2]
    props.push_back(entity_properties_t(1, 8, false, get_bit_bound<uint32_t>(), extensibility::ext_final, false));  // motorstate
    props.push_back(entity_properties_t(1, 9, false, bb_unset, extensibility::ext_final, false));                   // reserve[4]

    entity_properties_t::finish(props, keylist);
    props_end = props.data() + props.size();
    initialized.store(true, std::memory_order_release);
    return props;
}

template <>
propvec& get_type_props<::unitree_hg::msg::dds_::LowState_>() {
    static thread_local std::mutex mtx;
    static thread_local propvec props;
    static thread_local entity_properties_t* props_end = nullptr;
    static thread_local std::atomic_bool initialized{false};
    key_endpoint keylist;
    if (initialized.load(std::memory_order_relaxed)) {
        auto ptr = props.data();
        while (ptr < props_end) {
            (ptr++)->is_present = false;
        }
        return props;
    }
    std::lock_guard<std::mutex> lock(mtx);
    if (initialized.load(std::memory_order_relaxed)) {
        auto ptr = props.data();
        while (ptr < props_end) {
            (ptr++)->is_present = false;
        }
        return props;
    }
    props.clear();

    props.push_back(entity_properties_t(0, 0, false, bb_unset, extensibility::ext_final));
    props.push_back(entity_properties_t(1, 0, false, bb_unset, extensibility::ext_final, false));                   // version[2]
    props.push_back(entity_properties_t(1, 1, false, get_bit_bound<uint8_t>(), extensibility::ext_final, false));   // mode_pr
    props.push_back(entity_properties_t(1, 2, false, get_bit_bound<uint8_t>(), extensibility::ext_final, false));   // mode_machine
    props.push_back(entity_properties_t(1, 3, false, get_bit_bound<uint32_t>(), extensibility::ext_final, false));  // tick
    props.push_back(entity_properties_t(1, 4, false, bb_unset, extensibility::ext_final, false));                   // imu_state
    entity_properties_t::append_struct_contents(props, get_type_props<::unitree_hg::msg::dds_::IMUState_>());
    props.push_back(entity_properties_t(1, 5, false, bb_unset, extensibility::ext_final, false));                   // motor_state[35]
    entity_properties_t::append_struct_contents(props, get_type_props<::unitree_hg::msg::dds_::MotorState_>());
    props.push_back(entity_properties_t(1, 6, false, bb_unset, extensibility::ext_final, false));                   // wireless_remote[40]
    props.push_back(entity_properties_t(1, 7, false, bb_unset, extensibility::ext_final, false));                   // reserve[4]
    props.push_back(entity_properties_t(1, 8, false, get_bit_bound<uint32_t>(), extensibility::ext_final, false));  // crc

    entity_properties_t::finish(props, keylist);
    props_end = props.data() + props.size();
    initialized.store(true, std::memory_order_release);
    return props;
}

}  // namespace cdr
}  // namespace core
}  // namespace cyclonedds
}  // namespace eclipse
}  // namespace org
