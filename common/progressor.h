#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <unordered_map>
#include <vector>

#define DEFPB(fpb, cpb, name, precost, wight)     \
	Progressor *cpb = nullptr;                    \
	if (fpb)                                      \
	{                                             \
		cpb = new Progressor(name, precost, fpb); \
		fpb->addChild(cpb, wight);                \
	}
#define PBFUNC(pb, progress, lefttime, ret)   \
	if (pb)                                   \
	{                                         \
		ret = pb->update(progress, lefttime); \
	}

namespace COMMON_LYJ
{
	typedef std::function<int(std::string, float, float)> ProgressBarCB; // ret(name, progress, lefttime)
	class Progressor
	{
	public:
		// progress, lefttime, stagename, fullname
		typedef std::function<int(const float &, const float &, const std::string &, std::string &)> ProgressBarCBInner;

		Progressor() = delete;
		Progressor(Progressor &&) = delete;
		Progressor(const std::string &_name, const float &_preCost, Progressor *_father)
			: name_(_name), preCost_(_preCost), father_(_father)
		{
			ws_.push_back(0);
			cb_ = [this](const float &progress, const float &lefttime, const std::string &stagename, std::string &fullname) -> int
			{
				if (father_)
					return father_->update(progress, lefttime, stagename, fullname);
				return 0;
			};
		}
		Progressor(const std::string &_name, const float &_preCost, ProgressBarCB _cb)
			: name_(_name), preCost_(_preCost)
		{
			ws_.push_back(0);
			cb_ = [_cb](const float &progress, const float &lefttime, const std::string &, std::string &fullname) -> int
			{
				if (_cb)
					return _cb(fullname, progress, lefttime);
				return 0;
			};
		}
		~Progressor()
		{
			for (auto &c : childs_)
			{
				delete c;
				c = nullptr;
			}
		}

		inline const std::string &getName() const { return name_; }
		inline const float &getPreCost() const { return preCost_; }
		inline void addChild(Progressor *_child, int _w)
		{
			orders_[_child->getName()] = childs_.size();
			childs_.push_back(_child);
			_w += ws_.back();
			ws_.push_back(_w);
		}
		int update(const float &_progress, const float &_lefttime, const std::string &_stagename = "", std::string _fullname = "")
		{
			if (_stagename == "" || _stagename == name_)
				return cb_(_progress, _lefttime, name_, name_);
			else if (!childs_.empty() && orders_.count(_stagename))
			{
				std::string fullname = name_ + "_" + _fullname;
				int o = orders_[_stagename];
				float progress = ((ws_[o + 1] - ws_[o]) * _progress + ws_[o]) / ws_.back();
				float lefttime = _lefttime;
				for (size_t i = static_cast<size_t>(o + 1); i < childs_.size(); ++i)
					lefttime += childs_[i]->getPreCost();
				return cb_(progress, lefttime, name_, fullname);
			}
			return 0;
		}

	private:
		std::string name_ = "";
		float preCost_ = 0;

		Progressor *father_ = nullptr;
		std::vector<Progressor *> childs_;
		std::vector<int> ws_;
		std::unordered_map<std::string, int> orders_;

		ProgressBarCBInner cb_ = nullptr;
	};
}
