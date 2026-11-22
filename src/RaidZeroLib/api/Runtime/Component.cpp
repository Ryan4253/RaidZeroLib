#include "RaidZeroLib/api/Runtime/Component.hpp"

#include <format>
#include <stdexcept>

namespace rz {

namespace {

// constinit: safe to link into from constructors of globals in any translation unit.
constinit Component* allComponents = nullptr;

}  // namespace

Component::Component(std::string_view name) : name_(name), nextComponent(allComponents) { allComponents = this; }

Component::~Component() {
    for (Component** link = &allComponents; *link != nullptr; link = &(*link)->nextComponent) {
        if (*link == this) {
            *link = nextComponent;
            break;
        }
    }
}

void Component::validate(std::span<const std::reference_wrapper<Component>> components) {
    for (std::size_t i = 0; i < components.size(); ++i) {
        for (std::size_t j = i + 1; j < components.size(); ++j) {
            if (&components[i].get() == &components[j].get()) {
                throw std::logic_error(
                    std::format("{} is passed to rz::start more than once", components[i].get().name()));
            }
        }
    }
    for (const Component* component = allComponents; component != nullptr; component = component->nextComponent) {
        bool listed = false;
        for (const Component& passed : components) {
            listed = listed || &passed == component;
        }
        if (!listed) {
            throw std::logic_error(std::format("{} was constructed but not passed to rz::start, so it would never run",
                                               component->name()));
        }
    }
}

}  // namespace rz
