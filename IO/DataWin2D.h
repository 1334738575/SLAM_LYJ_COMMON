#ifndef QT_LYJ_DATAWIN2D_H
#define QT_LYJ_DATAWIN2D_H

#include "base/Base.h"
#include <fstream>
#include <opencv2/opencv.hpp>
#include "IO/BaseIO2.h"
#include "common/CommonAlgorithm.h"
#include "common/CompressedImage.h"

namespace COMMON_LYJ
{
    inline int64_t imagePair2Int64Inv(int first, int second)
    {
        const auto [low, high] = int642TwoImagePair(imagePair2Int64(first, second));
        return (static_cast<int64_t>(high) << 32) | low;
    }

	using Mth = std::pair<int, int>;
	using ImgInd = std::pair<int, int64_t>;
	enum class Data2DType
	{
		DEFAULT=0,
		POINT2D,
		LINE2D,
		EDGE2D
	};
	class Data2DAbr
	{
	public:
		Data2DAbr() {};
		~Data2DAbr() {};

		virtual void write_binary(std::ofstream& os) const = 0;
		virtual void read_binary(std::ifstream& is) = 0;

	public:
		Data2DType dataType = Data2DType::DEFAULT;

	protected:
        void writeMatches(std::ofstream& os, const std::map<int64_t, std::vector<Mth>>& allMatches) const
        {
            // New readers store both directions. Keep a single record per pair
            // on disk, including pairs supplied only in the reverse direction.
            auto keep = [&](int64_t id) {
                const auto [first, second] = int642TwoImagePair(id);
                return first <= second || allMatches.count(imagePair2Int64(first, second)) == 0;
            };
            int pairCount = 0;
            for (const auto& entry : allMatches)
                if (keep(entry.first))
                    ++pairCount;

            COMMON_LYJ2::writeBin(os, std::string("framePair"));
            COMMON_LYJ2::writeBin(os, pairCount);
            COMMON_LYJ2::writeBin(os, std::string("data"));
            for (const auto& [id, matches] : allMatches)
            {
                if (!keep(id))
                    continue;
                const auto [first, second] = int642TwoImagePair(id);
                const int count = static_cast<int>(matches.size());
                COMMON_LYJ2::writeBinDatas(os, first, second, count);
                if (!matches.empty())
                    COMMON_LYJ2::writeBinDirect<int>(os, &matches.front().first, 2ULL * matches.size());
            }
        }
		void readMatches(std::ifstream& is,
			std::map<int, std::vector<ImgInd>>& allImgPairs,
			std::map<int64_t, std::vector<Mth>>& allMatches)
		{
			std::string header2;
			COMMON_LYJ2::readBin<std::string&>(is, header2);
			int framePair = 0;
			COMMON_LYJ2::readBin<int&>(is, framePair);
			std::string header3;
			COMMON_LYJ2::readBin<std::string&>(is, header3);
            if (!is || header2 != "framePair" || header3 != "data" || framePair < 0)
            {
                is.setstate(std::ios::failbit);
                return;
            }
            allMatches.clear();
            allImgPairs.clear();
            for (int i = 0; i < framePair; ++i)
            {
                int first, second, count;
                COMMON_LYJ2::readBinDatas<int&, int&, int&>(is, first, second, count);
                if (!is || first < 0 || second < 0 || count < 0)
                {
                    is.setstate(std::ios::failbit);
                    return;
                }
                const auto pairId = imagePair2Int64(first, second);
                const auto [low, high] = int642TwoImagePair(pairId);
                const auto reverseId = imagePair2Int64Inv(low, high);
                auto& matches = allMatches[pairId];
                matches.resize(count);
                if (count > 0)
                    COMMON_LYJ2::readBinDirect<int>(is, &matches.front().first, 2ULL * count);
                if (!is)
                    return;
                allImgPairs[low].emplace_back(high, pairId);
                if (low == high)
                    continue;
                auto& reversed = allMatches[reverseId];
                reversed.resize(count);
                for (int j = 0; j < count; ++j)
                {
                    if (first > second)
                        std::swap(matches[j].first, matches[j].second);
                    reversed[j] = {matches[j].second, matches[j].first};
                }
                allImgPairs[high].emplace_back(low, reverseId);
            }
		}
	};


	class SLAM_LYJ_API Data2DPoint : public Data2DAbr
	{
	public:
		Data2DPoint();
		~Data2DPoint();

		// 通过 Data2DAbr 继承
		void write_binary(std::ofstream& os) const override;

		void read_binary(std::ifstream& is) override;

		std::vector<std::vector<cv::Point>> m_allKeyPoints;
		std::map<int, std::vector<ImgInd>> m_allKPImgPairs;
		std::map<int64_t, std::vector<Mth>> m_allPointMatches;
	private:

	};


	class SLAM_LYJ_API Data2DLine : public Data2DAbr
	{
	public:
		Data2DLine();
		~Data2DLine();

		// 通过 Data2DAbr 继承
		void write_binary(std::ofstream& os) const override;

		void read_binary(std::ifstream& is) override;

		std::vector<std::vector<cv::Vec4f>> m_allKeyLines;
		std::map<int, std::vector<ImgInd>> m_allKLImgPairs;
		std::map<int64_t, std::vector<Mth>> m_allLineMatches;
	private:

	};


	class SLAM_LYJ_API Data2DEdge : public Data2DAbr
	{
	public:
		Data2DEdge();
		~Data2DEdge();

		// 通过 Data2DAbr 继承
		void write_binary(std::ofstream& os) const override;

		void read_binary(std::ifstream& is) override;


		std::vector<std::vector<cv::Point>> m_allEdgePoints;
		std::map<int, std::vector<ImgInd>> m_allEPImgPairs;
		std::map<int64_t, std::vector<Mth>> m_allEdgeMatches;
	private:

	};


	SLAM_LYJ_API bool recordBin2D(const std::string& _dataHome2D,
		const Data2DPoint& _data2DPoint,
		const Data2DLine& _data2DLine,
		const Data2DEdge& _data2DEdge);
	SLAM_LYJ_API bool readBin2D(const std::string& _dataHome2D,
		Data2DPoint& _data2DPoint,
		Data2DLine& _data2DLine,
		Data2DEdge& _data2DEdge);

	SLAM_LYJ_API bool recordBin2DWithComImg(const std::string& _dataHome2D,
		const std::vector<CompressedImage>& _comImgs,
		const Data2DPoint& _data2DPoint,
		const Data2DLine& _data2DLine,
		const Data2DEdge& _data2DEdge);
	SLAM_LYJ_API bool readBin2DWithComImg(const std::string& _dataHome2D,
		std::vector<CompressedImage>& _comImgs,
		Data2DPoint& _data2DPoint,
		Data2DLine& _data2DLine,
		Data2DEdge& _data2DEdge);

}





#endif // !QT_LYJ_DATAWIN2D_H
