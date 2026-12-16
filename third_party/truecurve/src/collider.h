// Copyright 2021 The Manifold Authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once
#include <list>
#include <memory>
#include <mutex>
#include "manifold/common.h"
#include "parallel.h"
#include "utils.h"
#include "vec.h"

#ifdef _MSC_VER
#include <intrin.h>
#endif

#if (MANIFOLD_PAR == 1)
#include <tbb/combinable.h>
#endif

namespace manifold {

namespace collider_internal {
// Adjustable parameters
constexpr int kInitialLength = 128;
constexpr int kLengthMultiple = 4;
constexpr int kSequentialThreshold = 512;
// Fundamental constants
constexpr int kRoot = 1;

#ifdef _MSC_VER

#ifndef _WINDEF_
using DWORD = unsigned long;
#endif

uint32_t inline ctz(uint32_t value) {
  DWORD trailing_zero = 0;

  if (_BitScanForward(&trailing_zero, value)) {
    return trailing_zero;
  } else {
    // This is undefined, I better choose 32 than 0
    return 32;
  }
}

uint32_t inline clz(uint32_t value) {
  DWORD leading_zero = 0;

  if (_BitScanReverse(&leading_zero, value)) {
    return 31 - leading_zero;
  } else {
    // Same remarks as above
    return 32;
  }
}
#endif

constexpr inline bool IsLeaf(int node) { return node % 2 == 0; }
constexpr inline bool IsInternal(int node) { return node % 2 == 1; }
constexpr inline int Node2Internal(int node) { return (node - 1) / 2; }
constexpr inline int Internal2Node(int internal) { return internal * 2 + 1; }
constexpr inline int Node2Leaf(int node) { return node / 2; }
constexpr inline int Leaf2Node(int leaf) { return leaf * 2; }

struct CreateRadixTree {
  VecView<int> nodeParent_;
  VecView<std::pair<int, int>> internalChildren_;
  const VecView<const uint32_t> leafMorton_;

  int PrefixLength(uint32_t a, uint32_t b) const {
// count-leading-zeros is used to find the number of identical highest-order
// bits
#ifdef _MSC_VER
    // return __lzcnt(a ^ b);
    return clz(a ^ b);
#else
    return __builtin_clz(a ^ b);
#endif
  }

  int PrefixLength(int i, int j) const {
    if (j < 0 || j >= static_cast<int>(leafMorton_.size())) {
      return -1;
    } else {
      int out;
      if (leafMorton_[i] == leafMorton_[j])
        // use index to disambiguate
        out = 32 +
              PrefixLength(static_cast<uint32_t>(i), static_cast<uint32_t>(j));
      else
        out = PrefixLength(leafMorton_[i], leafMorton_[j]);
      return out;
    }
  }

  int RangeEnd(int i) const {
    // Determine direction of range (+1 or -1)
    int dir = PrefixLength(i, i + 1) - PrefixLength(i, i - 1);
    dir = (dir > 0) - (dir < 0);
    // Compute conservative range length with exponential increase
    int commonPrefix = PrefixLength(i, i - dir);
    int max_length = kInitialLength;
    while (PrefixLength(i, i + dir * max_length) > commonPrefix)
      max_length *= kLengthMultiple;
    // Compute precise range length with binary search
    int length = 0;
    for (int step = max_length / 2; step > 0; step /= 2) {
      if (PrefixLength(i, i + dir * (length + step)) > commonPrefix)
        length += step;
    }
    return i + dir * length;
  }

  int FindSplit(int first, int last) const {
    int commonPrefix = PrefixLength(first, last);
    // Find the furthest object that shares more than commonPrefix bits with the
    // first one, using binary search.
    int split = first;
    int step = last - first;
    do {
      step = (step + 1) >> 1;  // divide by 2, rounding up
      int newSplit = split + step;
      if (newSplit < last) {
        int splitPrefix = PrefixLength(first, newSplit);
        if (splitPrefix > commonPrefix) split = newSplit;
      }
    } while (step > 1);
    return split;
  }

  void operator()(int internal) {
    int first = internal;
    // Find the range of objects with a common prefix
    int last = RangeEnd(first);
    if (first > last) std::swap(first, last);
    // Determine where the next-highest difference occurs
    int split = FindSplit(first, last);
    int child1 = split == first ? Leaf2Node(split) : Internal2Node(split);
    ++split;
    int child2 = split == last ? Leaf2Node(split) : Internal2Node(split);
    // Record parent_child relationships.
    internalChildren_[internal].first = child1;
    internalChildren_[internal].second = child2;
    int node = Internal2Node(internal);
    nodeParent_[child1] = node;
    nodeParent_[child2] = node;
  }
};

template <typename F, const bool selfCollision, typename Recorder>
struct FindCollision {
  F& f;
  VecView<const Box> nodeBBox_;
  VecView<const std::pair<int, int>> internalChildren_;
  Recorder& recorder;

  using Local = typename Recorder::Local;

  inline int RecordCollision(std::invoke_result_t<F, const int> query, int node,
                             const int queryIdx, Local& local) {
    auto box = nodeBBox_[node];
    bool overlaps = box.DoesOverlap(query);
    if (overlaps && IsLeaf(node)) {
      int leafIdx = Node2Leaf(node);
      if (!selfCollision || leafIdx != queryIdx) {
        recorder.record(queryIdx, leafIdx, local);
      }
    }
    return overlaps && IsInternal(node);  // Should traverse into node
  }

  void operator()(const int queryIdx) {
    auto query = f(queryIdx);

    // early exit for empty boxes
    if constexpr (std::is_same_v<std::remove_cv_t<decltype(query)>, Box>) {
      if (query.min.x == std::numeric_limits<double>::infinity()) return;
    }

    // stack cannot overflow because radix tree has max depth 30 (Morton code) +
    // 32 (index).
    int stack[64];
    int top = -1;
    // Depth-first search
    int node = kRoot;
    Local& local = recorder.local();
    while (1) {
      int internal = Node2Internal(node);
      int child1 = internalChildren_[internal].first;
      int child2 = internalChildren_[internal].second;

      int traverse1 = RecordCollision(query, child1, queryIdx, local);
      int traverse2 = RecordCollision(query, child2, queryIdx, local);

      if (!traverse1 && !traverse2) {
        if (top < 0) break;   // done
        node = stack[top--];  // get a saved node
      } else {
        node = traverse1 ? child1 : child2;  // go here next
        if (traverse1 && traverse2) {
          stack[++top] = child2;  // save the other for later
        }
      }
    }
  }
};

struct BuildInternalBoxes {
  VecView<Box> nodeBBox_;
  VecView<int> counter_;
  const VecView<int> nodeParent_;
  const VecView<std::pair<int, int>> internalChildren_;

  void operator()(int leaf) {
    int node = Leaf2Node(leaf);
    do {
      node = nodeParent_[node];
      int internal = Node2Internal(node);
      if (AtomicAdd(counter_[internal], 1) == 0) return;
      nodeBBox_[node] = nodeBBox_[internalChildren_[internal].first].Union(
          nodeBBox_[internalChildren_[internal].second]);
    } while (node != kRoot);
  }
};

constexpr inline uint32_t SpreadBits3(uint32_t v) {
  v = 0xFF0000FFu & (v * 0x00010001u);
  v = 0x0F00F00Fu & (v * 0x00000101u);
  v = 0xC30C30C3u & (v * 0x00000011u);
  v = 0x49249249u & (v * 0x00000005u);
  return v;
}
}  // namespace collider_internal

template <typename F>
struct SimpleRecorder {
  using Local = F;
  F& f;

  inline void record(int queryIdx, int leafIdx, F& f) const {
    f(queryIdx, leafIdx);
  }
  Local& local() { return f; }
};

template <typename F>
inline SimpleRecorder<F> MakeSimpleRecorder(F& f) {
  return SimpleRecorder<F>{f};
}

/** @ingroup Private */
class Collider {
 public:
  Collider() {};

  Collider(const VecView<const Box>& leafBB,
           const VecView<const uint32_t>& leafMorton) {
    ZoneScoped;
    DEBUG_ASSERT(leafBB.size() == leafMorton.size(), userErr,
                 "vectors must be the same length");
    if (leafBB.size() == 0) return;
    int num_nodes = 2 * leafBB.size() - 1;
    // assign and allocate members
    nodeBBox_.resize_nofill(num_nodes);
    nodeParent_.resize(num_nodes, -1);
    internalChildren_.resize(leafBB.size() - 1, std::make_pair(-1, -1));
    // organize tree
    for_each_n(autoPolicy(NumInternal(), 1e4), countAt(0), NumInternal(),
               collider_internal::CreateRadixTree(
                   {nodeParent_, internalChildren_, leafMorton}));
    UpdateBoxes(leafBB);
  }

  void UpdateBoxes(const VecView<const Box>& leafBB) {
    ZoneScoped;
    DEBUG_ASSERT(leafBB.size() == NumLeaves(), userErr,
                 "must have the same number of updated boxes as original");
    // copy in leaf node Boxes
    auto leaves = StridedRange(nodeBBox_.begin(), nodeBBox_.end(), 2);
    copy(leafBB.cbegin(), leafBB.cend(), leaves.begin());
    // create global counters
    Vec<int> counter(NumInternal(), 0);
    // kernel over leaves to save internal Boxes
    for_each_n(autoPolicy(NumInternal(), 1e3), countAt(0), NumLeaves(),
               collider_internal::BuildInternalBoxes(
                   {nodeBBox_, counter, nodeParent_, internalChildren_}));
  }

  void Transform(const mat3x4& transform) {
    ZoneScoped;
    DEBUG_ASSERT(IsAxisAligned(transform), userErr,
                 "transform must be axis-aligned");
    for_each(autoPolicy(nodeBBox_.size()), countAt(0),
             countAt(nodeBBox_.size()), [&transform, this](size_t i) {
               nodeBBox_[i] = nodeBBox_[i].Transform(transform);
             });
  }

  template <const bool selfCollision = false, typename F, typename Recorder>
  void Collisions(Recorder& recorder, F f, int n, bool parallel = true) const {
    ZoneScoped;
    using collider_internal::FindCollision;
    if (internalChildren_.empty()) return;
    for_each_n(parallel ? autoPolicy(n, collider_internal::kSequentialThreshold)
                        : ExecutionPolicy::Seq,
               countAt(0), n,
               FindCollision<decltype(f), selfCollision, Recorder>{
                   f, nodeBBox_, internalChildren_, recorder});
  }

  // This function iterates over queriesIn and calls recorder.record(queryIdx,
  // leafIdx, local) for each collision it found.
  // If selfCollisionl is true, it will skip the case where queryIdx == leafIdx.
  // The recorder should provide a local() method that returns a Recorder::Local
  // type, representing thread local storage. By default, recorder.record can
  // run in parallel and the thread local storage can be combined at the end.
  // If parallel is false, the function will run in sequential mode.
  //
  // If thread local storage is not needed, use SimpleRecorder.
  template <const bool selfCollision = false, typename T, typename Recorder>
  void Collisions(Recorder& recorder, const VecView<const T>& queriesIn,
                  bool parallel = true) const {
    auto f = [queriesIn](const int i) { return queriesIn[i]; };
    Collisions<selfCollision>(recorder, f, queriesIn.size(), parallel);
  }

  static uint32_t MortonCode(vec3 position, Box bBox) {
    using collider_internal::SpreadBits3;
    vec3 xyz = (position - bBox.min) / (bBox.max - bBox.min);
    xyz = la::min(vec3(1023.0), la::max(vec3(0.0), 1024.0 * xyz));
    uint32_t x = SpreadBits3(static_cast<uint32_t>(xyz.x));
    uint32_t y = SpreadBits3(static_cast<uint32_t>(xyz.y));
    uint32_t z = SpreadBits3(static_cast<uint32_t>(xyz.z));
    return x * 4 + y * 2 + z;
  }

  static bool IsAxisAligned(const mat3x4& transform) {
    for (int row : {0, 1, 2}) {
      int count = 0;
      for (int col : {0, 1, 2}) {
        if (transform[col][row] == 0.0) ++count;
      }
      if (count != 2) return false;
    }
    return true;
  }

 // TrueCurve (2026-12-11, low memory): the tree without its boxes (its shape, kept for every solid: about 16 bytes
  // a triangle), and its boxes filled in again from the faces' own (when a tool needs them: ColliderCache).
  Collider WithoutBoxes() const {
    Collider out;
    out.nodeParent_ = nodeParent_;
    out.internalChildren_ = internalChildren_;
    return out;
  }
  void FillBoxes(const VecView<const Box>& leafBB) {
    if (NumLeaves() == 0 || leafBB.size() != NumLeaves()) return;
    nodeBBox_.resize_nofill(2 * NumLeaves() - 1);
    UpdateBoxes(leafBB);
  }
  bool HasBoxes() const { return NumLeaves() == 0 || !nodeBBox_.empty(); }
  size_t BoxBytes() const { return 2 * NumLeaves() * sizeof(Box); }
  size_t NumLeaves() const {
    return internalChildren_.empty() ? 0 : (NumInternal() + 1);
  };

 // TrueCurve (2026-12-11): bytes held, for the memory readout.
  size_t Bytes() const {
    return nodeBBox_.capacity() * sizeof(Box) + nodeParent_.capacity() * sizeof(int) +
           internalChildren_.capacity() * sizeof(std::pair<int, int>);
  }

 private:
  Vec<Box> nodeBBox_;
  Vec<int> nodeParent_;
  // even nodes are leaves, odd nodes are internal, root is 1
  Vec<std::pair<int, int>> internalChildren_;

  size_t NumInternal() const { return internalChildren_.size(); };
};

// TrueCurve (2026-12-11, owner: "optimize as much as possible" for a 4 GB machine): a solid's collision tree with
// its boxes, made when a tool first asks (Impl::GetCollider) and kept for the solids asked most recently, up to a
// budget (Manifold::SetColliderBudget); the others give their boxes back and make them again from their faces when
// asked. The boxes are about 96 bytes a triangle: half of a solid's memory. A copy starts empty (it makes its own).
class ColliderCache {
 public:
  ColliderCache() = default;
  ColliderCache(const ColliderCache&) {}
  ColliderCache& operator=(const ColliderCache&) {
    Reset();
    return *this;
  }
  ~ColliderCache() { Reset(); }
  // The tree with its boxes: this one's, or `shape` with its boxes made by `boxes` (the faces' boxes, in order).
  template <typename F>
  std::shared_ptr<const Collider> Get(const std::shared_ptr<const Collider>& shape, F boxes) const {
    if (!shape) return std::make_shared<const Collider>();
    if (shape->HasBoxes()) return shape;
    {
      std::lock_guard<std::mutex> hold(Lock());
      if (full_) {
        Touch();
        return full_;
      }
    }
    Vec<Box> faceBox;
    boxes(faceBox);
    auto made = std::make_shared<Collider>(*shape);
    made->FillBoxes(faceBox);
    std::shared_ptr<const Collider> keep;
    std::lock_guard<std::mutex> hold(Lock());
    if (!full_) {
      full_ = made;
      Used().push_front({this, made->BoxBytes()});
      Total() += made->BoxBytes();
      Trim();
    } else
      Touch();
    return full_;
  }
  // Seeded with the tree just made (its boxes at hand), so a chain of Booleans doesn't make them twice.
  void Seed(std::shared_ptr<const Collider> full) const {
    std::lock_guard<std::mutex> hold(Lock());
    Drop();
    full_ = std::move(full);
    Used().push_front({this, full_->BoxBytes()});
    Total() += full_->BoxBytes();
    Trim();
  }
  void Reset() const {
    std::lock_guard<std::mutex> hold(Lock());
    Drop();
  }
  size_t Bytes() const {
    std::lock_guard<std::mutex> hold(Lock());
    return full_ ? full_->Bytes() : 0;
  }
  static void SetBudget(size_t bytes) {
    std::lock_guard<std::mutex> hold(Lock());
    Budget() = bytes;
    Trim();
  }
  static void DropAll() {
    std::lock_guard<std::mutex> hold(Lock());
    while (!Used().empty()) Used().back().first->Drop();
  }

 private:
  mutable std::shared_ptr<const Collider> full_;
  using Entry = std::pair<const ColliderCache*, size_t>;
  static std::mutex& Lock() {
    static std::mutex m;
    return m;
  }
  static std::list<Entry>& Used() {
    static std::list<Entry> l;
    return l;
  }
  static size_t& Total() {
    static size_t t = 0;
    return t;
  }
  static size_t& Budget() {
    static size_t b = size_t(256) << 20;
    return b;
  }
  // (under Lock) this one to the front of the list
  void Touch() const {
    for (auto it = Used().begin(); it != Used().end(); ++it)
      if (it->first == this) {
        Used().splice(Used().begin(), Used(), it);
        return;
      }
  }
  // (under Lock) out of the list, its boxes given back (whoever is using them keeps them until done)
  void Drop() const {
    if (!full_) return;
    for (auto it = Used().begin(); it != Used().end(); ++it)
      if (it->first == this) {
        Total() -= it->second;
        Used().erase(it);
        break;
      }
    full_.reset();
  }
  // (under Lock) the oldest give theirs back while over the budget; the newest two always kept
  static void Trim() {
    while (Total() > Budget() && Used().size() > 2) Used().back().first->Drop();
  }
};

}  // namespace manifold
