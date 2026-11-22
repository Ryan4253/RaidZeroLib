#include "RaidZeroLib/api/Runtime/Component.hpp"

namespace rz {

namespace {

// constinit: safe to link into from constructors of globals in any translation unit.
constinit Component* allComponents = nullptr;

}  // namespace

Component::Component(std::string_view name) : name_(name) {
    Component** link = &allComponents;
    while (*link != nullptr) {
        link = &(*link)->nextComponent;
    }
    *link = this;  // append, so the list is in construction order
}

Component::~Component() {
    for (Component** link = &allComponents; *link != nullptr; link = &(*link)->nextComponent) {
        if (*link == this) {
            *link = nextComponent;
            break;
        }
    }
}

Task<> Component::runAll() {
    CORRAL_WITH_NURSERY(nursery) {
        // Each loop runs up to its first co_await as it starts, so the loops queue on their stage in this order.
        for (Component* component = allComponents; component != nullptr; component = component->nextComponent) {
            nursery.start([component] { return component->loop(); });
        }
        co_return corral::join;
    };
}

}  // namespace rz
