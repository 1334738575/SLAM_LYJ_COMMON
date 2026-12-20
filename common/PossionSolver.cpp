#include "PossionSolver.h"

namespace COMMON_LYJ
{
	ImagePossionSolver::ImagePossionSolver() {};
	ImagePossionSolver::~ImagePossionSolver() {};

	namespace
	{
		bool insideImage(const cv::Mat& _img, const int _x, const int _y)
		{
			return _x >= 0 && _x < _img.cols && _y >= 0 && _y < _img.rows;
		}

		void addColor(const cv::Mat& _img, const int _x, const int _y, Eigen::Vector3d& _ret)
		{
			const cv::Vec3b& v3Tmp = _img.at<cv::Vec3b>(_y, _x);
			for (int i = 0; i < 3; ++i)
				_ret(i) += v3Tmp(i);
		}

		void subtractColor(const cv::Mat& _img, const int _x, const int _y, Eigen::Vector3d& _ret)
		{
			const cv::Vec3b& v3Tmp = _img.at<cv::Vec3b>(_y, _x);
			for (int i = 0; i < 3; ++i)
				_ret(i) -= v3Tmp(i);
		}
	}

	void ImagePossionSolver::getDDX(const Eigen::Vector2i& _l, std::vector<Eigen::Triplet<double>>& _vs, bool _updateVs, Eigen::Vector3d& _ddX)
	{
		int x = _l(0);
		int y = _l(1);
		_ddX.setZero();
		if (mask_->at<uchar>(y, x) == 0)
		{
			if (_updateVs)
			{
				_vs.emplace_back(loc2Inds_[y * src_->cols + x], loc2Inds_[y * src_->cols + x], 1);
			}
			addColor(*tgt_, x, y, _ddX);
			return;
		}


		int coeff = 4;
		auto func = [&](const int& _x, const int& _y)
			{
				if (_x >= 0 && _x < src_->cols && _y >= 0 && _y < src_->rows)
				{
					if (_updateVs && mask_->at<uchar>(_y, _x) != 0)
					{
						_vs.emplace_back(loc2Inds_[y * src_->cols + x], loc2Inds_[_y * src_->cols + _x], -1);
					}
					if (mask_->at<uchar>(_y, _x) == 0)
					{
						addColor(*tgt_, _x, _y, _ddX);
					}
				}
			};
		int lx = _l(0) - 1;
		func(lx, y);
		int rx = _l(0) + 1;
		func(rx, y);
		int uy = _l(1) - 1;
		func(x, uy);
		int dy = _l(1) + 1;
		func(x, dy);
		if (_updateVs)
		{
			_vs.emplace_back(loc2Inds_[y * src_->cols + x], loc2Inds_[y * src_->cols + x], coeff);
		}

		auto funcGetLaplas = [&](const cv::Mat& _im, Eigen::Vector3d& _r)
			{
				const cv::Vec3b& v3 = _im.at<cv::Vec3b>(y, x);
				for (int i = 0; i < 3; ++i)
					_r(i) += (coeff * (int)(v3(i)));
				if (insideImage(_im, lx, y))
					subtractColor(_im, lx, y, _r);
				if (insideImage(_im, rx, y))
					subtractColor(_im, rx, y, _r);
				if (insideImage(_im, x, uy))
					subtractColor(_im, x, uy, _r);
				if (insideImage(_im, x, dy))
					subtractColor(_im, x, dy, _r);

				//const cv::Vec3d& l = srcLap_.at<cv::Vec3d>(y, x);
				//for (int i = 0; i < 3; ++i)
				//	_ddX(i) += l(i);
			};
		Eigen::Vector3d rrrSrc = Eigen::Vector3d::Zero();
		Eigen::Vector3d rrrTgt = Eigen::Vector3d::Zero();
		funcGetLaplas(*src_, rrrSrc);
		funcGetLaplas(*tgt_, rrrTgt);
		for (int i = 0; i < 3; ++i)
		{
			//double d = std::abs(rrrSrc(i)) > std::abs(rrrTgt(i)) ? rrrSrc(i) : rrrTgt(i);
			double d = rrrSrc(i);
			_ddX(i) += d;
		}
		return;
	}
	void ImagePossionSolver::possionSolve(cv::Mat& _src, cv::Mat& _tgt, cv::Mat& _mask, cv::Point2i& _center)
	{
		vs_.clear();
		loc2Inds_.clear();
		src_ = nullptr;
		tgt_ = nullptr;
		mask_ = nullptr;
		if (_src.empty() || _tgt.empty())
			return;
		if (_src.type() != CV_8UC3 || _tgt.type() != CV_8UC3)
			return;
		int sh = _src.rows;
		int sw = _src.cols;
		int th = _tgt.rows;
		int tw = _tgt.cols;
		if (sh <= 0 || sw <= 0 || sh > th || sw > tw)
			return;
		cv::Rect rect(_center.x - sw / 2, _center.y - sh / 2, sw, sh);
		cv::Rect tgtRect(0, 0, tw, th);
		if ((rect & tgtRect) != rect)
			return;
		cv::Mat tgt = _tgt(rect);
		tgt_ = &tgt;
		//tgt_->setTo(cv::Scalar(0, 0, 0));
		//tgt_->setTo(cv::Scalar(128, 128, 128));
		//cv::Rect rectSrc(sw / 4, sh / 4, sw * 2 / 4, sh * 2 / 4);
		//cv::Mat maskSrc = _src(rectSrc);
		//src_->setTo(cv::Scalar(100, 100, 100));
		//maskSrc.setTo(cv::Scalar(255, 255, 255));
		cv::Mat workingMask;
		if (_mask.empty()) {
			_mask = cv::Mat(_src.rows, _src.cols, CV_8UC1);
			_mask.setTo(0);
			if (sw > 2 && sh > 2)
			{
				cv::Rect rect2(1, 1, sw - 2, sh - 2);
				cv::Mat mask2 = _mask(rect2);
				mask2.setTo(255);
			}
		}
		if (_mask.size() != _src.size() || _mask.type() != CV_8UC1)
			return;
		_mask.copyTo(workingMask);
		workingMask.row(0).setTo(0);
		workingMask.row(sh - 1).setTo(0);
		workingMask.col(0).setTo(0);
		workingMask.col(sw - 1).setTo(0);
		src_ = &_src;
		mask_ = &workingMask;
		center_ = _center;
		//cv::Laplacian(*src_, srcLap_, CV_64F, 3, 1, 0, cv::BORDER_DEFAULT);
		//cv::Laplacian(*tgt_, tgtLap_, CV_64F, 3, 1, 0, cv::BORDER_DEFAULT);
		//cv::imshow("src", *src_);
		//cv::imshow("tgt", *tgt_);
		//cv::imshow("mask", *mask_);
		//cv::imwrite("D:/tmp/possion/mask.png", *mask_);
		//cv::waitKey();

		std::vector<Eigen::Vector2i> Locs;
		Locs.reserve(sh * sw);
		int cnt = 0;
		for (int r = 0; r < sh; ++r)
		{
			for (int c = 0; c < sw; ++c)
			{
				//if (mask_->at<uchar>(r, c) == 0)
					//continue;
				Locs.emplace_back(c, r);
				loc2Inds_[r * sw + c] = cnt;
				++cnt;
			}
		}

		for (int i = 0; i < 3; ++i)
		{
			Bs_[i].resize(cnt);
			Bs_[i].setZero();
			Xs_[i].resize(cnt);
			Xs_[i].setZero();
		}
		vs_.reserve(static_cast<size_t>(cnt) * 5);

		Eigen::Vector3d ddX;
		for (int i = 0; i < cnt; ++i)
		{
			getDDX(Locs[i], vs_, true, ddX);
			Bs_[0](i) = ddX(0);
			Bs_[1](i) = ddX(1);
			Bs_[2](i) = ddX(2);
		}

		if (!solve())
		{
			src_ = nullptr;
			tgt_ = nullptr;
			mask_ = nullptr;
			return;
		}

		for (int i = 0; i < cnt; ++i)
		{
			auto& v3 = tgt.at<cv::Vec3b>(Locs[i](1), Locs[i](0));
			for (int j = 0; j < 3; ++j)
			{
				int x = Xs_[j](i) > 255 ? 255 : Xs_[j](i);
				x = x < 0 ? 0 : x;
				//if (x > 255 || x < 0)
				//	std::cout << " 1111" << std::endl;
				v3(j) = (uchar)x;
			}
		}
		src_ = nullptr;
		tgt_ = nullptr;
		mask_ = nullptr;
		//cv::imshow("tgt2", tgt);
		//cv::waitKey();
	}

}
