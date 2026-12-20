#include "DataWin2D.h"


namespace COMMON_LYJ
{

	Data2DPoint::Data2DPoint()
	{
		dataType = Data2DType::POINT2D;
	}
	Data2DPoint::~Data2DPoint()
	{
	}
	void Data2DPoint::write_binary(std::ofstream& os) const
	{
		{
			std::string header = "point2d";
			COMMON_LYJ2::writeBin<const std::string&>(os, header);
			std::string header2 = "frameSize";
			COMMON_LYJ2::writeBin<const std::string&>(os, header2);
			int imgSize = m_allKeyPoints.size();
			COMMON_LYJ2::writeBin<const int&>(os, imgSize);
			std::string header3 = "data";
			COMMON_LYJ2::writeBin<const std::string&>(os, header3);
			int imgId;
			int kpSize;
			for (int i = 0; i < imgSize; ++i)
			{
				const auto& kps = m_allKeyPoints[i];
				imgId = i;
				kpSize = kps.size();
				COMMON_LYJ2::writeBin<const int&>(os, imgId);
				COMMON_LYJ2::writeBin<const int&>(os, kpSize);
				uint64_t sz = kpSize * 2;
				if (sz == 0)
					continue;
				COMMON_LYJ2::writeBinDirect<int>(os, &(kps[0].x), sz);
				//for (int j = 0; j < kpSize; ++j)
				//{
				//	const cv::Point& kp = kps[j];
				//	const int& x = kp.x;
				//	const int& y = kp.y;
				//	COMMON_LYJ2::writeBinDatas<const int&, const int&>(os, x, y);
				//}
			}
		}

		{
			std::string header = "pointmatch2d";
			COMMON_LYJ2::writeBin<const std::string&>(os, header);
			writeMatches(os, m_allPointMatches);
		}
	}
	void Data2DPoint::read_binary(std::ifstream& is)
	{
		{
			std::string header;
			COMMON_LYJ2::readBin<std::string&>(is, header);
			std::string header2;
			COMMON_LYJ2::readBin<std::string&>(is, header2);
			int imgSize;
			COMMON_LYJ2::readBin<int&>(is, imgSize);
			std::string header3;
			COMMON_LYJ2::readBin<std::string&>(is, header3);

			int imgId = 0;
			int pointSize = 0;
			m_allKeyPoints.resize(imgSize);
			for (int i = 0; i < imgSize; ++i) {
				COMMON_LYJ2::readBin<int&>(is, imgId);
				COMMON_LYJ2::readBin<int&>(is, pointSize);
				m_allKeyPoints[i].resize(pointSize);
				uint64_t sz = pointSize * 2;
				if (sz == 0)
					continue;
				COMMON_LYJ2::readBinDirect<int>(is, &(m_allKeyPoints[i][0].x), sz);
				//for (int j = 0; j < pointSize; ++j) {
				//	COMMON_LYJ2::readBinDatas<int&, int&>(is, m_allKeyPoints[i][j].x, m_allKeyPoints[i][j].y);
				//}
			}
		}
		{
			std::string header;
			COMMON_LYJ2::readBin<std::string&>(is, header);
			readMatches(is, m_allKPImgPairs, m_allPointMatches);
		}
	}




	Data2DLine::Data2DLine()
	{
		dataType = Data2DType::LINE2D;
	}
	Data2DLine::~Data2DLine()
	{
	}
	void Data2DLine::write_binary(std::ofstream& os) const
	{
		{
			std::string header = "line2d";
			COMMON_LYJ2::writeBin<const std::string&>(os, header);
			std::string header2 = "frameSize";
			COMMON_LYJ2::writeBin<const std::string&>(os, header2);
			int imgSize = m_allKeyLines.size();
			COMMON_LYJ2::writeBin<const int&>(os, imgSize);
			std::string header3 = "data";
			COMMON_LYJ2::writeBin<const std::string&>(os, header3);
			int imgId;
			int lSize;
			for (int i = 0; i < imgSize; ++i)
			{
				const auto& ls = m_allKeyLines[i];
				imgId = i;
				lSize = ls.size();
				COMMON_LYJ2::writeBin<const int&>(os, imgId);
				COMMON_LYJ2::writeBin<const int&>(os, lSize);
				uint64_t sz = lSize * 4;
				if (sz == 0)
					continue;
				COMMON_LYJ2::writeBinDirect<float>(os, &(ls[0][0]), sz);
				//for (int j = 0; j < lSize; ++j)
				//{
				//	const cv::Vec4f& kp = ls[j];
				//	COMMON_LYJ2::writeBinDatas<const float&, const float&, const float&, const float&>(os, kp[0], kp[1], kp[2], kp[3]);
				//}
			}
		}

		{
			std::string header = "linematch2d";
			COMMON_LYJ2::writeBin<const std::string&>(os, header);
			writeMatches(os, m_allLineMatches);
		}
	}
	void Data2DLine::read_binary(std::ifstream& is)
	{
		{
			std::string header;
			COMMON_LYJ2::readBin<std::string&>(is, header);
			std::string header2;
			COMMON_LYJ2::readBin<std::string&>(is, header2);
			int imgSize;
			COMMON_LYJ2::readBin<int&>(is, imgSize);
			std::string header3;
			COMMON_LYJ2::readBin<std::string&>(is, header3);

			int imgId = 0;
			int lineSize = 0;
			m_allKeyLines.resize(imgSize);
			for (int i = 0; i < imgSize; ++i) {
				COMMON_LYJ2::readBin<int&>(is, imgId);
				COMMON_LYJ2::readBin<int&>(is, lineSize);
				m_allKeyLines[i].resize(lineSize);
				uint64_t sz = lineSize * 4;
				if (sz == 0)
					continue;
				COMMON_LYJ2::readBinDirect<float>(is, &(m_allKeyLines[i][0][0]), sz);
				//for (int j = 0; j < lineSize; ++j) {
				//	COMMON_LYJ2::readBinDatas<float&, float&, float&, float&>(is, m_allKeyLines[i][j][0], m_allKeyLines[i][j][1], m_allKeyLines[i][j][2], m_allKeyLines[i][j][3]);
				//}
			}
		}
		{
			std::string header;
			COMMON_LYJ2::readBin<std::string&>(is, header);
			readMatches(is, m_allKLImgPairs, m_allLineMatches);
		}
	}






	Data2DEdge::Data2DEdge()
	{
		dataType = Data2DType::EDGE2D;
	}
	Data2DEdge::~Data2DEdge()
	{
	}
	void Data2DEdge::write_binary(std::ofstream& os) const
	{
		{
			std::string header = "edge2d";
			COMMON_LYJ2::writeBin<const std::string&>(os, header);
			std::string header2 = "frameSize";
			COMMON_LYJ2::writeBin<const std::string&>(os, header2);
			int imgSize = m_allEdgePoints.size();
			COMMON_LYJ2::writeBin<const int&>(os, imgSize);
			std::string header3 = "data";
			COMMON_LYJ2::writeBin<const std::string&>(os, header3);
			int imgId;
			int kpSize;
			for (int i = 0; i < imgSize; ++i)
			{
				const auto& kps = m_allEdgePoints[i];
				imgId = i;
				kpSize = kps.size();
				COMMON_LYJ2::writeBin<const int&>(os, imgId);
				COMMON_LYJ2::writeBin<const int&>(os, kpSize);
				uint64_t sz = kpSize * 2;
				if (sz == 0)
					continue;
				COMMON_LYJ2::writeBinDirect<int>(os, &(kps[0].x), sz);
				//for (int j = 0; j < kpSize; ++j)
				//{
				//	const cv::Point& kp = kps[j];
				//	const int& x = kp.x;
				//	const int& y = kp.y;
				//	COMMON_LYJ2::writeBinDatas<const int&, const int&>(os, x, y);
				//}
			}
		}

		{
			std::string header = "edgematch2d";
			COMMON_LYJ2::writeBin<const std::string&>(os, header);
			writeMatches(os, m_allEdgeMatches);
		}
	}
	void Data2DEdge::read_binary(std::ifstream& is)
	{
		{
			std::string header;
			COMMON_LYJ2::readBin<std::string&>(is, header);
			std::string header2;
			COMMON_LYJ2::readBin<std::string&>(is, header2);
			int imgSize;
			COMMON_LYJ2::readBin<int&>(is, imgSize);
			std::string header3;
			COMMON_LYJ2::readBin<std::string&>(is, header3);

			int imgId = 0;
			int pointSize = 0;
			m_allEdgePoints.resize(imgSize);
			for (int i = 0; i < imgSize; ++i) {
				COMMON_LYJ2::readBin<int&>(is, imgId);
				COMMON_LYJ2::readBin<int&>(is, pointSize);
				m_allEdgePoints[i].resize(pointSize);
				uint64_t sz = pointSize * 2;
				if (sz == 0)
					continue;
				COMMON_LYJ2::readBinDirect<int>(is, &(m_allEdgePoints[i][0].x), sz);
				//for (int j = 0; j < pointSize; ++j) {
				//	COMMON_LYJ2::readBinDatas<int&, int&>(is, m_allEdgePoints[i][j].x, m_allEdgePoints[i][j].y);
				//}
			}
		}
		{
			std::string header;
			COMMON_LYJ2::readBin<std::string&>(is, header);
			readMatches(is, m_allEPImgPairs, m_allEdgeMatches);
		}
	}


	SLAM_LYJ_API bool recordBin2D(const std::string& _dataHome2D, const Data2DPoint& _data2DPoint, const Data2DLine& _data2DLine, const Data2DEdge& _data2DEdge)
	{
		std::string data2DPath = _dataHome2D + "/FeaturesAndMatches.bin";
		return COMMON_LYJ2::writeBinFile<const Data2DPoint&, const Data2DLine&, const Data2DEdge&>(data2DPath, _data2DPoint, _data2DLine, _data2DEdge);
	}
	SLAM_LYJ_API bool readBin2D(const std::string& _dataHome2D, Data2DPoint& _data2DPoint, Data2DLine& _data2DLine, Data2DEdge& _data2DEdge)
	{
		std::string data2DPath = _dataHome2D + "/FeaturesAndMatches.bin";
		return COMMON_LYJ2::readBinFile<Data2DPoint, Data2DLine, Data2DEdge>(data2DPath, _data2DPoint, _data2DLine, _data2DEdge);
	}
	SLAM_LYJ_API bool recordBin2DWithComImg(const std::string& _dataHome2D, const std::vector<CompressedImage>& _comImgs, const Data2DPoint& _data2DPoint, const Data2DLine& _data2DLine, const Data2DEdge& _data2DEdge)
	{
		std::string data2DPath = _dataHome2D + "/FeaturesAndMatchesWithComImgs.bin";
		return COMMON_LYJ2::writeBinFile<const std::vector<CompressedImage>& , const Data2DPoint&, const Data2DLine&, const Data2DEdge&>(data2DPath, _comImgs, _data2DPoint, _data2DLine, _data2DEdge);
	}
	SLAM_LYJ_API bool readBin2DWithComImg(const std::string& _dataHome2D, std::vector<CompressedImage>& _comImgs, Data2DPoint& _data2DPoint, Data2DLine& _data2DLine, Data2DEdge& _data2DEdge)
	{
		std::string data2DPath = _dataHome2D + "/FeaturesAndMatchesWithComImgs.bin";
		return COMMON_LYJ2::readBinFile<std::vector<CompressedImage>, Data2DPoint, Data2DLine, Data2DEdge>(data2DPath, _comImgs, _data2DPoint, _data2DLine, _data2DEdge);
	}
}